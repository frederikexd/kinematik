# Blind prediction: the PoliTO suspension test bench (Petrolo 2021)

**Source.** Margherita Petrolo, *Experimental analysis and modelling of a suspension test bench*, Politecnico di
Torino MSc thesis, 2021. A left front double wishbone on a bench, moved vertically by hand with a jack; wheel-centre
position from three potentiometers (±0.5 mm), camber and caster from two inclinometers (±0.03°), steer from a
potentiometer.

**What was read before predicting.** The table of contents and figure captions; chapter 2 (the bench, its sensors,
axes and angle conventions, Figs. 2.1.2 and 2.1.3); section 3.1 (the test plan); and section 4.1 up to the
coordinate tables (Tables 4.1.1 to 4.1.7, Fig. 4.1.1 naming the points). The coordinates are the bench's CAD, which
the author measured by hand on the bench and found to agree within a few mm. The measured results (sections 3.2 to
3.2.4) and the thesis's own simulation results (sections 4.4 onward) were not read.

**What this tests.** The kinematics of a rigid double wishbone against a physical bench: wheel-centre
movement along x and y, camber, **caster** and **steer** (bump steer) against vertical wheel travel. KinematiK's
camber was blind-tested before (Chalmers scale models); caster, steer and the wheel-centre path have not been tested
against hardware.

**Prediction.** `predictions.json`, made by `predict.py`: for the five mounting positions (E, the reference, and C,
A, G, I, which move the upper arm), the change from the reference position at wheel-centre travel of -100, -50, +50
and +100 mm. Conventions as the thesis gives them (ISO 8855): x forward, y left (outboard on this left wheel), z up;
camber + top outward; caster + steering axis top rearward; steer + front of the wheel turned left.

sha256 of `predictions.json`: `0475ab0a1522437e053e759e0b6d07a4558f9558dfc06e8a9170166fea445436`

**Assumptions, declared now.**
- The steering link (H to G, the bench's steering potentiometer) is a rigid link of fixed length during each test,
  as a tie rod is: the thesis locks it with a screw to set the steering angle.
- Only changes from travel 0 are predicted. The wheel is a wooden disc with one centre point, so static camber and
  steer are not given.
- The spring is removed on the bench; the nominal spring and tyre radius in `predict.py` do not affect any predicted
  quantity.
- Mounting positions C, A, G and I use the thesis's coordinates for D, E and F; every other point as at E.

**How the measurements are read, set now.** From the chapter 3 test-bench plots for the tests at steering angle 0,
no spacers and the spring potentiometer at its reference: the first test (position E) and the fourth test
(positions C, A, G, I). Each curve's value at travel 0 is subtracted, so a measured change is compared with a
predicted change. The plots are images: each curve is read at the four travels by locating it against the plot's
gridlines, and the reading resolution is reported with the results. Where a plot shows the rising and falling
strokes apart, their mean is used. Where the travel axis or a sign differs from the conventions above, the plot's
own axis labels and Figs. 2.1.2 and 2.1.3 decide the mapping. A quantity or position the thesis does not plot is not
scored. If a test-bench plot cannot be read, the thesis's trend curve for it is used instead, and the results say
so.

**Comparison, set now** (`score.py`), per point:

| Quantity | Hit | Partial | Miss |
|---|---|---|---|
| Wheel-centre x and y change | ≤ 3 mm | ≤ 6 mm | > 6 mm |
| Camber, caster and steer change | ≤ 0.5° | ≤ 1.0° | > 1.0° |

The position bands allow for the few-mm difference between the bench and its CAD. Every point is reported, misses
included.
