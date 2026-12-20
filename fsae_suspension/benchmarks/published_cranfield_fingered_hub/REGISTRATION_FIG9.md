# Registration: the vented-disc model against a cross flow it never saw (Cranfield, Figure 9)

Registered 2026-12-20T04:20:00Z. Same paper as `REGISTRATION.md` (Tirovic, Topouris and Sherwood, Proc IMechE Part D
234(1) 2020).

**Why.** Against Figure 7 (still air), KinematiK read about half the measured convection on this vented disc
(`RESULTS.md`). `suspension/vented_disc.py` adds the missing path, convection in the vane channels, with one constant
fitted on Figure 7. Fitted points cannot validate a fit, so the model is tested here on Figure 9, the same disc in a
parallel cross flow, which the fit never saw.

**What was seen.** The paper's text and Figure 7. Figure 9 has not been viewed. The text gives two of its values
(about 55 W/m²K at 25 km/h with proportional rotation, about 110 at 50 km/h with triple rotation); those two are not
scored. At them the vented model gives 29.0 and 96.8, and KinematiK today 37.1 and 75.4: seen before registering,
nothing changed for it.

**Interrupted first attempt.** This work was first written in an attempt that a session restart cut off. Its files
were found and checked before this was committed: the channel constant refitted from Figure 7 alone came to 0.04498
(0.0450 in the model), and every prediction was regenerated from the code and matched. Figure 9 has not been viewed
in the session that commits this file; whether the cut-off attempt viewed it cannot be shown, and nothing in its
files depends on it.

**Scored.** The solid hub disc's convective coefficient at 275 °C in parallel cross flow, every plotted air speed and
each of the four rotation ratios, except the two points above. Two models, each on its own:

- **vented model**: `vented_disc.h_vented(VentedDisc(288, 182, 10, 37, 6, 0.1321, 0.1174), rpm, crossflow_ms=U,
  t_disc_c=275, t_amb_c=20)`. The 10 mm gap and 6 mm vane width are assumed (the paper does not give them).
- **KinematiK today**: `brake_thermal.h_rotating_disc(288, ratio x U, wheel_radius_mm=303.5, crossflow_ms=U, ...)`
  over the wetted area.

"Proportional" rotation is a 303.5 mm wheel at the air speed (the paper's Figure 7 mapping); the ratios scale it.

| Air speed | Proportional | 1.5x | 2x | 3x |
|---|---|---|---|---|
| 25 km/h | (not scored) | 36.5 / 38.3 | 43.4 / 39.8 | 56.8 / 43.3 |
| 30 km/h | 32.9 / 42.9 | 41.4 / 44.4 | 49.4 / 46.1 | 65.3 / 50.1 |
| 35 km/h | 36.6 / 48.5 | 46.2 / 50.2 | 55.4 / 52.1 | 73.5 / 56.7 |
| 40 km/h | 40.1 / 54.0 | 50.7 / 55.8 | 61.3 / 58.0 | 81.5 / 63.1 |
| 45 km/h | 43.5 / 59.3 | 55.3 / 61.4 | 67.0 / 63.8 | 89.2 / 69.3 |
| 50 km/h | 46.8 / 64.5 | 59.8 / 66.7 | 72.6 / 69.4 | (not scored) |

W/m²K, vented model / KinematiK today. At the chart's exact air speeds the same calls are recomputed.

**Pass:** a model passes when at least 80 % of the scored points are within 30 % of the chart reading; every point
and the share within 30 % are reported. Not scorable if the chart cannot be read to 15 % or does not show the solid
hub disc separately. Declared limits: the cross flow is credited to the outer surfaces only, not to driving air
through the channels; one disc at one temperature, so a pass would not validate other vented discs. No change to
either model against this figure.

| File | sha256 |
|---|---|
| registration_fig9.json | `88fda90159c72a38cce316b051fbfa0b2d08e8977c7d86348f325a5d58c7e92b` |
| fsae_suspension/suspension/vented_disc.py | `e6dd5013b11fe8fde185c8dce5f94b754a9850504008fcc4f794a33d41ab66e3` |
| fsae_suspension/suspension/brake_thermal.py | `e41876516b143a3d92b25106fa2eda7633a909c532a54037a8684d5b8df9134c` |
