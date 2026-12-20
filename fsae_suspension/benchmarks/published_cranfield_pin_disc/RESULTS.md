# Result: a pin-vented disc in still air (Cranfield, Mingozzi et al. 2023), blind

Scored 2026-12-20 against the registration pushed at 20:27:22 PST (commit 96d4310), before the paper was opened. Only
its abstract had been seen.

**KinematiK passes; the vented-disc model misses.** A model passed with at least 80 % of the 16 measured points within
30 %:

| | Within 30 % | Pattern |
|---|---|---|
| KinematiK today (`h_rotating_disc`, over the wetted area) | **16 of 16** | 9 to 17 % low at every point |
| Vented-disc model v2 | 0 of 16 | 58 to 76 % high at every point |

Measured / KinematiK today / vented v2, W/m²K, disc at 200 °C:

| rpm | Values |
|---|---|
| 200 | 11.5 / 9.9 (-14 %) / 20.3 (+76 %) |
| 400 | 19.1 / 17.2 (-10 %) / 33.1 (+73 %) |
| 600 | 26.9 / 23.7 (-12 %) / 45.7 (+70 %) |
| 800 | 34.1 / 29.9 (-12 %) / 57.5 (+69 %) |
| 1100 | 44.9 / 38.5 (-14 %) / 74.2 (+65 %) |
| 1400 | 54.8 / 46.8 (-15 %) / 90.0 (+64 %) |
| 1700 | 64.7 / 54.6 (-16 %) / 105.1 (+62 %) |
| 2000 | 74.8 / 62.2 (-17 %) / 119.7 (+60 %) |

Disc at 300 °C:

| rpm | Values |
|---|---|
| 200 | 11.2 / 9.9 (-12 %) / 19.4 (+73 %) |
| 400 | 19.0 / 17.2 (-10 %) / 31.5 (+66 %) |
| 600 | 26.1 / 23.7 (-9 %) / 42.7 (+64 %) |
| 800 | 32.8 / 29.9 (-9 %) / 53.8 (+64 %) |
| 1100 | 43.6 / 38.5 (-12 %) / 69.4 (+59 %) |
| 1400 | 53.0 / 46.8 (-12 %) / 84.1 (+59 %) |
| 1700 | 62.0 / 54.6 (-12 %) / 98.3 (+59 %) |
| 2000 | 70.8 / 62.2 (-12 %) / 111.9 (+58 %) |

**Inputs.** From the paper: outer diameter 304 mm, inner diameter 164 mm, wetted area 0.311 m², radiative area
0.194 m². It does not state the disc thickness or the pin count and size. The registration gave defaults for the pin
width and the gap as a share of the thickness, but none for the thickness itself or the pin count, a gap in the
protocol. It does not change either verdict: over 80 combinations (20 to 60 pins per row, 6 to 16 mm gap, 4 to 10 mm
pins) the vented model is never within 30 % (47 to 113 % high), and KinematiK today does not use those inputs.

**What it shows.** The vented model was fitted on a back-vented disc with 37 curved vanes, which pump a lot of air. This
disc is anti-coning and pin-vented: its air has to enter through a narrow gap and turn 90° into the channels, and the
paper notes that it "does not exhibit high flow rates". Its channels add little, so the flat spinning-disc correlation
KinematiK already uses lands within 17 %, and a model that credits the channels the way the Lotus disc earned it reads
60 % high. The declared limit (pins, anti-coning) is where it failed.

Together with the Lotus disc (`../published_cranfield_fingered_hub/`), KinematiK's existing convection brackets the
two discs: within 17 % for a pin-vented anti-coning disc, about half for a curved-vane back-vented one. How much the
channels add depends on how well the disc pumps, and one fitted constant does not carry from one design to the other.
