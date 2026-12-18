# Result: IPC-2152 1-oz internal chart (Jouppi 2010), a miss

**Verdict: miss.** 23 of 68 scored points are within the registered band (all of them were needed for a hit, 75 %
for a partial). Registered in commit `4f5d8c0` before the chart's curves were read; predictions unchanged since
(sha256 `d926e2ca…`, see [REGISTRATION.md](REGISTRATION.md)).

**How the chart was read.** As registered: from the PDF's vector paths (`read_chart.py`), axes calibrated on the
gridlines, each curve matched to the label at its end. The curves stop at 700 sq mil, so the 800 sq mil column is
not scored, and the 100 °C curve leaves the plot (30 A) just before 600 sq mil. That leaves 68 of the 80 registered
points. The chart's currents are in `chart_points.csv`, the scores in `results.json` (`score.py`).

## What KinematiK got wrong

KinematiK's current for each rise and cross-section, against the chart's: + means KinematiK allows more current
than IPC-2152. ✗ marks a point outside the band (KinematiK's rise at the chart's current more than 15 % or 2 °C
from the curve's).

| Rise | 100 sq mil | 200 | 300 | 400 | 500 | 600 | 700 |
|---|---|---|---|---|---|---|---|
| 1 °C | +34 % | +56 % | +70 % | +83 % | +90 % | +98 % | +105 % |
| 2 °C | +27 % | +47 % | +60 % | +71 % | +78 % | +84 % | +91 % |
| 5 °C | +19 % | +36 % ✗ | +47 % ✗ | +56 % ✗ | +62 % ✗ | +68 % ✗ | +72 % ✗ |
| 10 °C | +13 % ✗ | +28 % ✗ | +38 % ✗ | +46 % ✗ | +51 % ✗ | +56 % ✗ | +60 % ✗ |
| 20 °C | +7 % | +20 % ✗ | +29 % ✗ | +36 % ✗ | +40 % ✗ | +45 % ✗ | +48 % ✗ |
| 30 °C | +4 % | +16 % ✗ | +24 % ✗ | +30 % ✗ | +34 % ✗ | +38 % ✗ | +42 % ✗ |
| 45 °C | +1 % | +12 % ✗ | +19 % ✗ | +25 % ✗ | +29 % ✗ | +33 % ✗ | +36 % ✗ |
| 60 °C | -1 % | +9 % ✗ | +16 % ✗ | +22 % ✗ | +25 % ✗ | +28 % ✗ | +32 % ✗ |
| 75 °C | -3 % | +7 % | +14 % ✗ | +19 % ✗ | +22 % ✗ | +26 % ✗ | +28 % ✗ |
| 100 °C | -5 % | +4 % | +10 % ✗ | +16 % ✗ | +19 % ✗ | above the plot | not drawn |

- **It is optimistic almost everywhere.** KinematiK allows more current than the chart at 65 of 68 points.
- **The error grows with cross-section.** At 100 sq mil and rises of 20 °C or more it is within 7 %; at 700 sq mil
  it is 28 to 105 % too high. The shape is wrong, not only the constant: IPC-2221's A^0.725 rises faster with
  cross-section than this chart does, so no single constant fits both narrow and wide traces.
- **The band flatters the low curves.** All 14 points on the 1 and 2 °C curves pass, but only because of the 2 °C
  floor: KinematiK's current there is 27 to 105 % above the chart's. Without them, 9 of 54 pass.

## What it means, and what it does not

The chart is IPC-2152's worst case: a conductor inside a 0.070 in polyimide board, no copper planes, still air.
Boards with copper planes, or thicker FR-4, run cooler, and IPC-2152 gives corrections for them that KinematiK does
not apply. So this does not show how far off KinematiK is on a typical team board. It does show that on a board
like the baseline, KinematiK's trace check can pass a wide trace that IPC-2152 would size larger.

Nothing in the model was changed for this result. Any change to the trace model is a separate commit, says it was
made after this test, and is not scored against this chart.

## After this result

Added in a later commit, after this test: a second opinion from IPC-2152's baseline, I = 0.0730 ΔT^0.5355 A^0.5526,
fitted to this chart (every point within 5.5 % in current). The trace checks keep IPC-2221 and now flag a trace that
passes it but would run past the limit on IPC-2152's worst-case board. Because the fit was made on this chart, the
chart cannot test it; that needs another IPC-2152 chart, registered first. This result stays a miss.

Hold-out checks on the same chart (`tests/test_ipc2152_jouppi_benchmark.py`): refitted without each rise curve in
turn, the formula predicts the left-out curve within 6.2 % in current, every point in the band; fitted on traces up
to 400 sq mil it predicts 500 to 700 within 5.1 %; fitted on rises up to 20 °C it predicts 30 to 100 °C within 6.5 %.
IPC-2221's form, with its constant refitted the same way, fails the narrow-to-wide check. These test the formula's
shape on IPC-2152's own chart; they do not test it on real boards.
