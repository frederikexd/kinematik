# Blind registration: a plain-finned car radiator in a wind tunnel (University of Michigan, 1975)

Registered 2026-12-30T14:18:50Z, before any measured value from the paper was seen. Source: Yang and Clark, International
Journal of Heat and Mass Transfer 18 (1975) 311-317, free at deepblue.lib.umich.edu (2027.42/22138).

**What was seen:** the search-result extract and the paper's setup, taken out by a reader told to leave out every
result: the core's dimensions, test conditions, definitions, uncertainty, and which figures hold the results. No
measured value, curve or trend for the dry plain-finned core. Measured data for similar cores (Kays and London) are
well known in the field, so this is blind to this paper's numbers, not to the subject.

**Why.** KinematiK's radiator model has one scored blind test, a miss on a car where airflow and heat into the coolant
were uncertain too. Here the air is ducted through the core and the paper states every dimension the model needs.

**Predicted:** the air side's Colburn factor j (heat transfer, dimensionless) of the plain-finned core, tested dry.

| Reynolds number (4 r_h G / mu) | j predicted |
|---|---|
| 500 | 0.01106 |
| 1000 | 0.00619 |
| 1500 | 0.00478 |
| 2000 | 0.00443 |

**Model:** `suspension.radiator_geometry.ua_from_geometry` with straight fins and **no factor on top**. Its air film was
improved just before this registration, from another published surface (benchmarks/platefin_measured), so this is its
first blind test. An earlier draft of this registration with the previous air film was never published.
The 1.4 that the radiator check applies by default comes from one radiator; the result with it is in
predictions.json and will be reported, not scored.

**Core as stated:** 30.5 x 30.5 cm face, 7 cm deep; flat tubes 0.33 cm thick, 1.27 cm apart across the air; continuous
copper fins, 3.94 per cm, 0.0762 mm thick. The model gives the paper's own hydraulic diameter and free-flow area
within 1 %. Assumed: air at 20 °C, and the tube rows as one deep tube.

**Scoring:**

- Measured j is read from the dry plain-finned series in Figure 5, on the log axes, at each Reynolds number above: the
  straight line in log scale between the two nearest measured points. Points outside the measured range are dropped.
- Each point: a hit within 20 % of the measured j, a partial within 35 %, otherwise a miss.
- One curve is one test. **Hit** if every point is a hit, **partial** if every point is within 35 %, otherwise **miss**.
- Not scorable with fewer than three points, if the dry series cannot be told apart from the spray runs, or if the
  figure cannot be read to 10 %.
- The paper states about 5 % uncertainty on its heat transfer.

**Declared limits.** Reynolds numbers of 500 to 2000 only, the range of a slow car or a bench fan. The gaps between tube rows and the staggered layout
can disturb the air and raise j; the model leaves that out, so it is more likely to read low than high. Straight fins
only: a hit says nothing about zigzag or louvred fins, or about air going around a radiator on a car or a bench. No
change to the model against this paper.

| File | sha256 |
|---|---|
| predictions.json | `e0627a21ae9c4afcdc3509e85d6c2a29b11a2fb75e10b33f64c32ca82514d1dc` |
| fsae_suspension/suspension/radiator_geometry.py | `540cd8b73d23a922d451137d9180cf6b9fa82fba260d8f74ad50ee6f83eba7e0` |
| fsae_suspension/scripts/michigan_radiator_predict.py | `bad761b95d08f9740ee377f70bb3c4f4c9eaeb937c4c8c9c78e9d23c58fa347c` |
