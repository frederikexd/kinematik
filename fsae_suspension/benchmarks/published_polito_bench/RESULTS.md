# Result: the PoliTO bench could not be scored as registered

**Verdict: not scored.** The registration (commit `1344611`) predicted changes from the reference position (wheel
centre at z = 325.4 mm in the bench's CAD) at -100, -50, +50 and +100 mm of travel, and fixed that "a quantity or
position the thesis does not plot is not scored". Once the measurements were opened, no registered point could be
read:

- **The plotted ranges don't cover the registered points.** The first test (position E) is plotted from z = 280 to
  350 mm, which holds the reference but none of ±50 or ±100 mm. The fourth test (all five positions) is plotted from
  z = 350 to 480 mm, which leaves out the reference, so no change from it can be read.
- **The plots' axes don't share the CAD's origin.** At position E and the same z, the first test reads x ≈ 441 mm
  and the fourth x ≈ 459 mm, against 481.75 mm in the CAD. So the reference position cannot be located on the
  fourth test's plots either.
- **The mounting positions disagree inside the thesis.** Tables 4.1.2 to 4.1.5 move the upper arm by 40 mm between
  positions; the text of section 3.2.4 says 4 mm. The predictions used the tables, as registered.

Extrapolating the thesis's trend polynomials to the reference, or choosing new points after seeing the plots, would
be scoring by a rule written after the data. Neither was done. Nothing in the model was changed.

## One thing seen that needs a look

Not blind and not scored, noted because it may point to a fault. On the fourth test's steer plot at position E,
the measured steer rises by about 2.5° as the wheel centre rises 100 mm. KinematiK predicts the steer falling by about
4.6° over a 100 mm rise. The opposite sign could come from the sign convention used for a left wheel, from the
steering link's points, or from the solver.

**Checked afterwards: not the solver.** An independent rigid-body solve of the published points, written without
KinematiK code and in the bench's own axes (so with no mirroring of the left wheel), gives KinematiK's wheel-centre
path, steer and camber at position E to within 0.01 mm and 0.02° (`tests/test_polito_bench_independent.py`). So for
the geometry the thesis publishes, KinematiK's numbers and signs are right. The difference lies between that geometry
or the bench's own steer convention and the bench as built: the 40 mm against 4 mm disagreement shows the published
points cannot all be trusted, and the steering link on the bench may not run where the CAD puts it. That is not
resolved, and the measurement stays unscored.

## The lesson for the next registration

The registration chose travel points without knowing what range the thesis would plot, and assumed the plots used
the CAD's origin. A registration from a paper's figures now states a rule that works on whatever range is plotted:
the change across the plotted range of each curve, with the travel taken from the plot's own axis.
[`docs/registration-checklist.md`](../../../docs/registration-checklist.md) says so.
