# Blind prediction: IPC-2152 1-oz internal-conductor chart (Jouppi 2010)

**Source.** Michael R. Jouppi, *The Value of IPC-2152*, IPC APEX Expo 2010, paper S22-03. Figure 4,
"1-oz Internal Conductor Sizing Chart" (chart label `1ozAirIntPoly07`): current against cross-section, one curve
per temperature rise. IPC sells the standard; this paper prints one of its baseline charts.

**What the chart is.** IPC-2152's baseline: 1-oz conductors inside a 0.070 in polyimide board with no copper planes,
in still air, tested to IPC-TM-650 2.5.4.1a. It is a chart drawn from measurements, not the raw measurements.

**What was read before predicting.**
- The abstract and the opening discussion (page 1), the "Baseline" paragraph (page 5) and the reference list.
- Figure 4's text layer: the axes (current 0 to 30 A, cross-section 0 to 800 sq mil) and the curve labels (1, 2, 5,
  10, 20, 30, 45, 60, 75 and 100 °C). The text extraction also printed those labels at their heights on the page,
  which gives a rough idea of where the curves end. That was seen; the curves themselves were not read.
- One sentence on page 4: "The old charts oversize conductors."
- Figure 5's axis labels and range (current reductions from 0 to -2.5 A for heavier copper at the same
  cross-section). Not a part of this test: KinematiK's equation has no copper-weight effect at a fixed cross-section.

Before this paper, KinematiK already rated inner-layer traces like outer ones, citing published IPC-2152 findings
(Brooks; Adam, SEMI-THERM 2004). Its constant, 0.048 × 0.975, was calibrated on the 1956 NBS measurements behind
IPC-2221 (Figure 2 of this paper shows those). Nothing in the model is changed for this test.

**Prediction.** `predictions.json`, made by `predict.py` from `suspension/electronics.py` (`Trace.temp_rise_c`,
I = k ΔT^0.44 A^0.725): the current for each of the ten rises at cross-sections 100 to 800 sq mil, every 100.

sha256 of `predictions.json`: `d926e2cae276f3a6a6d59e7feb0bdabc01303048151dd160eae966c7944bba2e`

**How the chart is read, set now.** Figure 4's curves are read from the PDF's vector paths: the axes are calibrated
from the tick positions, each curve is matched to its label, and its current at each registered cross-section is
interpolated linearly along the path. Grid points where a curve is not drawn inside the plot are not scored. If the
curves cannot be told apart in the vector data, the rendered figure is digitised instead, and the results say so.

**Comparison, set now.** `score.py`, by the trace rule in `docs/MEASURED_VALIDATION_PROTOCOL.md` (section B): at the
chart's current, KinematiK's rise must be within 15 % of the curve's rise or 2 °C, whichever is larger. The current
difference is reported for every point too, because the 2 °C floor is loose on the 1, 2 and 5 °C curves.

| Points within the band | Verdict |
|---|---|
| All | hit |
| At least 75 % | partial |
| Fewer | miss |

**What this tests.** KinematiK's trace-heating equation against IPC-2152's conservative baseline (no planes,
polyimide, still air). It does not test boards with copper planes, FR-4, outer layers or heavier copper, and the chart
is drawn from measurements rather than being them. Every result is reported, misses included.
