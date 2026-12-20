# Result: lift-curve slope of three tapered 45° swept wings, NACA TN 1671, blind

Scored 2026-12-20 against the registration pushed at 21:22:37 PST (commit e8e7fd6), before the report was opened.

**1 hit, 2 partials, no miss.** The blind part, the two tapered wings: **2 partials**.

| Taper ratio | Measured (1/deg) | KinematiK (1/deg) | Difference | Verdict |
|---|---|---|---|---|
| 1.00 | 0.0453 | 0.0458 | +1.0 % | hit (not independent: probably TN 1669's wing 5, already seen) |
| 0.50 | 0.0445 | 0.0482 | +8.3 % | partial |
| 0.25 | 0.0450 | 0.0492 | +9.1 % | partial |

Read from the report's Figure 6 at 300 dpi, axis calibrated on its gridlines, each circle by the centroid of its
outline (about ±0.0002 per degree). The taper-1.00 circle sits on the theory curve; read by eye it is 0.0451 (+1.6 %),
the same verdict.

**What it shows.** KinematiK predicts the lift slope rising by 7 % as the taper falls from 1.00 to 0.25 at constant
quarter-chord sweep, because the leading edge sweeps less. The tunnel found it almost unchanged, the report's own
conclusion, and notes that the Weissinger lifting-surface theory it compares with gets the trend wrong as well. So the
tapered wings read 8 to 9 % high: within 10 %, outside the 5 % hit band.

For an FSAE wing: on a swept, tapered element of aspect ratio near 2.6, expect KinematiK's lift slope to read up to
about 10 % high.
