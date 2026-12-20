# Result: a vented disc rotating in still air (Cranfield, Figure 7)

Scored 2026-12-20 against the registration pushed at 19:53:31 PST (commit f9e8e26), before Figure 7 was viewed. The
paper's text had been read, so this is not a blind test of the paper: it is a prediction of one chart made before
the chart was looked at.

**Both variants miss.** Solid hub Lotus Elise S2 disc, average convective coefficient rotating in still air at 275 °C:

| rpm | Measured (W/m²K) | V1: wetted area | V2: default area |
|---|---|---|---|
| 444 | 39.9 | 18.1 (−55 %) | 5.4 (−86 %) |
| 881 | 64.8 | 31.3 (−52 %) | 9.4 (−86 %) |
| 1331 | 91.1 | 43.5 (−52 %) | 13.0 (−86 %) |
| 1775 | 113.7 | 54.7 (−52 %) | 16.4 (−86 %) |
| 2225 | 138.6 | 65.6 (−53 %) | 19.7 (−86 %) |

Readings by pixel position, about ±0.75 W/m²K. The two plotted points below the registered range (106 and 213 rpm)
are reported, not scored: V1 is 62 and 57 % low there.

**What it shows.** With the disc's wetted area, KinematiK's rotating-disc convection is about half the measured value
at every speed: the trend with speed is right (the paper's own exponent is close to the 0.8 the model uses), the level
is not. A flat-disc correlation does not count the air the vanes pump through the channels. With its default area
the model credits a vented disc with about a third of its wetted area as well, and reads seven times low.

**What it means for users.** For a vented disc spinning in open air, KinematiK understates convection: rotor
temperatures read high, the safe side for a brakes check, but not a number to quote. Give a vented rotor its wetted
area, and treat the convection as a lower bound until a vented-disc factor is registered and checked on data the
model has not seen. No change is made against this figure.
