# Blind prediction: MacPherson strut, Chalmers 2017

**Source.** Öhammar, Grundén, Jaleby, Arvidsson, Hellsten, Medbo, *Design and 3D Printing of Down-scaled Passenger
Vehicle Chassis*, Chalmers University of Technology, bachelor's thesis 2017:04. The MacPherson corner was built as a
1:5 scale model, 3D printed, and measured by hand.

**What was read before predicting.** Only Appendix A.1 (the full-size MacPherson hardpoints, mm). The measured
MacPherson results in Appendix B were not read before `predictions.json` was committed. The double-wishbone column of
Appendix B was read earlier, for the separate double-wishbone test in `../published_chalmers_scale/`.

**A bug this test found first.** Setting up the prediction showed that KinematiK's MacPherson template held the strut
at a fixed direction in the car, so it could slide but not tilt. On a real MacPherson the strut swivels about its top
mount. On this corner the old template gave:

| Wheel travel (full size) | Old template (fixed strut) | Fixed template (strut swivels) |
|---|---|---|
| -100 mm | +9.49° | +1.40° |
| -50 mm | +3.37° | +0.06° |
| +50 mm | -3.19° | -1.43° |
| +100 mm | -3.30° | -1.42° |

The template now keeps the strut axis fixed in the knuckle and passing through the top mount
(`ThroughLine` in `suspension/topology.py`). The fixed template matches an independent rigid-knuckle solve to 1e-6°
(`tests/test_topology.py::test_macpherson_strut_swivels_about_its_top_mount`). The bug was found from the physics of
the strut, before any measured value was seen; the prediction below is from the fixed template.

**Prediction.** `predictions.json`, made by `predict.py`: camber and toe from -150 to +150 mm of full-size wheel travel
(-30 to +30 mm at 1:5), every 5 mm full size. Static camber (-0.90°) comes from the two wheel-centre points in
Appendix A.1; static toe is 0. The tyre radius (310 mm full size) is assumed; it does not affect camber or toe over
wheel travel. The file gives both the lower-ball-joint travel the template drives and the wheel-centre travel.

sha256 of `predictions.json`: `42c34e404174eba74e0d5ed8b79ffe3c1bb44d2f7b18f87bdf244d068cc04111`

**Comparison, set before reading the results.** Appendix B gives static camber, camber at full jounce and full rebound,
and the wheel travel at each, measured on the 1:5 model. Each measured camber is compared with the prediction at the
measured wheel travel (the `wheel_centre_travel_1to5_mm` column):

| Difference | Verdict |
|---|---|
| ≤ 0.5° | hit |
| 0.5–1.0° | partial |
| > 1.0° | miss |

The same bands as the double-wishbone test, for the same reason: the thesis says the team had no precision measuring
tools. Every result is reported, misses included.

**What this tests.** The rigid MacPherson kinematics against a physical, hand-measured scale model. It does not test
loads, compliance or a full-size car.
