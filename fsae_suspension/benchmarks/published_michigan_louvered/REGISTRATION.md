# Blind registration: a louvered car radiator at other air flows, from one measured point

Registered 2026-12-30T14:28:25Z, before the louvered core's results were looked at. Source: Yang and Clark, International
Journal of Heat and Mass Transfer 18 (1975) 311-317, free at deepblue.lib.umich.edu (2027.42/22138).

**The question.** A team measures its radiator at one air flow. Can KinematiK give its heat transfer at the others? This
is not a prediction from the radiator's dimensions: that missed on this paper's plain-finned core
([result](../published_michigan_radiator/RESULTS.md)).

**What was seen, stated plainly.** The paper's full text, and page 5 with the graphs of its plain and perforated cores.
Those two were used for open practice ([numbers](practice.json)): from one point each, KinematiK was within 5 %. The
louvered core's graphs, Figures 1 and 2 on page 4, had not been looked at by whoever made this prediction, and the text
gives no value of its dry heat transfer. So this is blind to the louvered core, not to the paper or its wind tunnel.

**Predicted:** the overall heat transfer coefficient U, tested dry, relative to its measured value at Reynolds number
1000, from `suspension.cooling.ua_at_flow`, unchanged since it was written for an earlier test:

| Reynolds number | U / U at 1000 |
|---|---|
| 500 | 0.763 |
| 1500 | 1.160 |
| 2000 | 1.282 |

**Scoring:**

- Measured U is read from the dry curve (spray rate 0.0) in Figure 2, against the figure's own axis marks. The value at
  1000 is the one measured point given to KinematiK, and is not scored.
- Each of the three points: a hit within 20 % of the measured U, a partial within 35 %, otherwise a miss. **The worst
  point decides the test.** These are the limits of this project's other radiator tests this month. The number of points
  within 10 %, the limit of an earlier test of this scaling, is reported too.
- The error without the scaling (U held at its measured value) is reported next to it. On the practice cores it was up
  to 33 %, so a hit is not automatic.
- Not scorable if the dry curve cannot be told apart, does not cover 500 to 2000, or cannot be read to 5 %.

**Declared limits.** One wind tunnel, one core, Reynolds numbers 500 to 2000, one water condition. Louvers are expected to
react more strongly to air flow than the scaling assumes, so an error near 10 % would be no surprise. An easier test than
one from dimensions, since a measured point is used. No change to the model against this result.

| File | sha256 |
|---|---|
| predictions.json | `4d71664afaa97ac659e0ce982fc8aa5bfe7d8918f7057047dacbd099f2b8f132` |
| practice.json | `77a74003558b670d5aa29051a33f1de467e4193b40d727818cf4979f991e10d0` |
| fsae_suspension/scripts/michigan_louvered_predict.py | `52216ff05d7fb04b90351cd4c1989422450a77c5b019a433b904406268e8efca` |
| fsae_suspension/suspension/cooling.py | `d4fee5710f332957629d788027f6e4f982b94b56a4753f1d5ada30559b669f9d` |
