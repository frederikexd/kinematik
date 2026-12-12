# Result: lift-curve slope of five rectangular wings, ARC CP-916

Compared after the registration in `REGISTRATION.md` (predictions sha256 `84e34fb7…b5010468`, pushed before any
result in the report was read). Measured slope: least-squares line through every corrected point between -4° and +4°
in Tables 12–16, transcribed in `measured.json`.

**Re 1.6 × 10⁶ (the registered comparison)**

| Aspect ratio | Measured (1/deg) | Predicted (1/deg) | Difference | Verdict |
|---|---|---|---|---|
| 4.0 | 0.06177 | 0.06417 | +3.9 % | hit |
| 2.5 | 0.04909 | 0.05059 | +3.0 % | hit |
| 1.4 | 0.03254 | 0.03424 | +5.2 % | partial |
| 1.0 | 0.02408 | 0.02608 | +8.3 % | partial |
| 0.5 | 0.01217 | 0.01384 | +13.8 % | **miss** |

**Re 3.2 × 10⁶ (reported separately, as registered):** +2.5 %, +3.0 %, +7.3 %, +8.3 % and +14.7 % for aspect ratios
4.0 to 0.5: the same verdicts.

**Second reading, the report's own Table 18** (experimental slope at zero lift, two wings): 3.5 /rad at aspect ratio
4.0 and 0.70 /rad at 0.5. Against these the prediction is +5.0 % (partial, by a hair) and +13.3 % (miss).

Two hits, two partials and one miss. Every difference is an over-prediction, as stated beforehand, and it grows as the
aspect ratio falls: about 3–4 % at aspect ratios 4 and 2.5, 14 % at 0.5.

**The miss.** No cause is claimed, since the registration named only the expected direction. Candidates: the solver
models a sharp-edged flat rectangle, while the wings had rounded tips and 10 % thickness, and a rounded tip removes a
larger share of the span at aspect ratio 0.5 than at 4; very low aspect ratio wings also lift non-linearly from their
tip vortices even at small incidence. The report's own inviscid lifting-surface method (Table 18, k = 1.00, original
method) over-predicts as well: 3.91 and 0.75 /rad, against KinematiK's 3.68 and 0.79.

**What this shows.** The first comparison of KinematiK's vortex lattice with measured wings: within 4 % at the
aspect ratios of a typical FS front or rear wing, over-predicting more as the aspect ratio falls, 14 % at 0.5. It does
not test ground effect, multi-element wings, endplates or stall.
