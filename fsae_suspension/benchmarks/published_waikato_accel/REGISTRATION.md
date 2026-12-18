# Blind prediction: W-FS-18 standing-start acceleration (Piebenga 2021)

**Source.** Nicholas Piebenga, *Effect of drivetrain set up on acceleration, torque, shifting and track times*,
University of Waikato thesis, 2021. Waikato's W-FS-18 Formula SAE car (KTM 690 Duke R single cylinder,
six-speed gearbox, chain final drive), with acceleration tested over a coned 75 m straight; Table 4 lists the
five rear sprockets the testing set out to compare.

**What was read before predicting.** The table of contents; sections 3.1.1 and 3.1.2 (the car, the test method and
the logged channels: Tables 1, 4 and 5); Table 6 (gear ratios) and Table 7 in section 4.1.2; and Figure 39 (the
dynamometer screen). A search of pages 1 to 68 for aero and shifting terms was also run, and the figure titles
of section 4.2.2 were listed (acceleration run times for the 48, 44 and 39-tooth sprockets), without opening the
figures. The measured results
(section 1.1.4, section 4.2 and everything after section 4.1.2) were not read.

**Prediction.** `predictions.json`, made by `predict.py` with `ice_powertrain.simulate_launch`: for each rear
sprocket (39, 42, 44, 46 and 48 teeth with the 16-tooth front), the 75 m time from rest, the speed at 75 m, and the
time to 40, 60 and 80 km/h. The predicted order is 39 fastest, then 42, 44, 46, 48.

sha256 of `predictions.json`: `1876f89fe5455ef56751f047ce964ae620a8f733ced2f037f8c4cead539d53f2`

**Inputs.**

| Input | Value | Basis |
|---|---|---|
| Mass | 266 kg (191 kg wet + 75 kg driver) | Table 1 |
| Rear weight share, CG height, wheelbase | 50 %, 0.305 m, 1535 mm | Table 1 |
| Torque curve | Figure 39, read from its pixels, 4500 to 8000 rpm; flat below 4500 rpm | Figure 39 |
| Redline | 8000 rpm, the dyno curve's last point | assumed |
| Primary, gears | 79/36; 2.5, 1.75, 1.333, 1.095, 0.957, 0.870 | Table 6 (the ratios in brackets; some fractions are printed upside down) |
| Final drive | rear teeth / 16 | Table 4 |
| Tyre radius | 18.0 in / 2 × 0.97 (loaded), as the ledger protocol | Table 1 |
| Drivetrain efficiency | 1.0: Figure 39 is a hub dynamometer whose ratio (11.520 = primary × 2nd × 48/16) folds the chain and gearbox losses into its engine torque | Figure 39 |
| Launch | clutch slipping with the engine held at peak-torque rpm (5043), then optimal upshifts | assumed |
| Shift time, grip (μ 1.4), aero, rolling resistance, inertias | KinematiK defaults (`Gearbox`, `ICEVehicle`) | assumed, never chosen for this car |

**Comparison, set now** (`score.py`). Whatever the thesis reports as measured numbers for these setups, read as
follows (the rule from the registration checklist: it works on whatever is reported):
- The quantities: a time from rest to any distance up to 150 m (75 m included), the speed at any such distance, a
  time from rest to a speed, or a time between two speeds (a rolling-start split). Anything not listed in
  `predictions.json` is computed by `predict.py`'s own launch, unchanged (`score.py` names each quantity).
- Several runs per setup: their mean. Only a best run reported: the best.
- Numbers from text or tables. Where only a plot exists, read against its gridlines, with the reading resolution
  reported. A setup the thesis does not report is not scored. A run the thesis says was aborted or compromised is
  not scored, and the results say which. A timed run whose start or end the thesis does not define is scored as a
  75 m run from rest, the event it describes, and the results say so.

| Difference from the measured value | Verdict |
|---|---|
| ≤ 3 % | hit |
| ≤ 6 % | partial |
| > 6 % | miss |

With times for three or more sprockets, the predicted order is also scored (Spearman rank correlation),
reported beside the points.

**What this tests.** KinematiK's combustion launch model (clutch slip, traction limit, shifts, drag) on one car with
a published dyno curve. A human driver with a manual clutch launches differently from the model's held rpm, and grip
is a default; both are declared, not tuned.
