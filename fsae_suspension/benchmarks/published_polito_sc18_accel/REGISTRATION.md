# Blind prediction: the SC18's logged acceleration run (Marongiu, PoliTo)

**Source.** Luca Raimondo Marongiu, *Creation and Validation of a Formula SAE Vehicle Model*, Politecnico di Torino
thesis (academic year 2019-2020). Squadra Corse PoliTo's SC18: four AMK wheel motors, a 14.82 planetary reduction,
an 80 kW power limit and a full aero package. The thesis validates its own model against a run logged on a 75 m
straight laid out as the Formula SAE acceleration course.

**What was read before predicting.** The table of contents; section 2.1 (mass, weight split, CG height, wheelbase,
track, motors, reduction, aero); in section 3.2, the CG-height table and the powertrain pages; section 4.1 (the
course). Before the thesis was opened, an outside summary of it was read for its inputs only. The logged run and
every comparison (section 4.2 onward) were not read.

**Prediction.** `predictions.json`, made by `predict.py` with `laptime.acceleration_time` from rest: the 75 m time,
the speed at 75 m, and the time to 40, 60, 80 and 100 km/h. Primary: 3.41 s, 120.6 km/h at 75 m (the motors' top
speed), 0-100 km/h in 2.04 s.

sha256 of `predictions.json`: `186623c51b39cc54fdcaec39246942031120744c58d43067d605c5b004926cf5`

**Inputs.**

| Input | Value | Basis |
|---|---|---|
| Mass | 268 kg: 200 kg car + 68 kg driver | 200 kg, section 2.1 and 3.2; the driver is not given, so the prediction ledger's 68 kg |
| Rear share, CG height, wheelbase, track | 56 %, 245 mm, 1525 mm, 1200 mm | section 2.1 |
| Motors | 4 × 21 N·m, 20000 rpm, reduction 14.82 | section 2.1, 3.2 |
| Power | 80 kW, the car's limit | section 2.1 |
| Loaded wheel radius | 237 mm | section 3.2 |
| Aero | CdA 1.03 m², ClA 3.7 m² | section 2.1's "Cx and Cz", read as areas; their ratio is the stated efficiency, 3.6 |
| Drive | all-wheel, a torque plateau then constant power (`MotorMap.from_peak`) | section 2.1 |
| Grip, drivetrain efficiency, rolling resistance | KinematiK defaults (`default_tire`, `Powertrain`) | assumed, never chosen for this car |

Reported beside it, not scored: the same run at 200 kg, in case the thesis's 200 kg already includes the driver.

**Not modelled, declared now.** The car's torque split between front and rear motors and its traction control
(section 3.2 says both shape the real limits); the driver's throttle.

**How the measurement is read, set now.** From the logged run the thesis shows for the acceleration manoeuvre,
using the speed signal it treats as the vehicle's reference speed:
- Scored only if the trace starts from standstill. The time origin is the first motion: the last sample at zero
  speed before the speed rises.
- From a speed-against-time trace: the time from the first motion to 40, 60, 80 and 100 km/h, each speed the trace
  reaches. From a speed-against-distance trace instead: the speed at 10, 25, 50 and 75 m. Both, if both are shown.
- Any 75 m time, or other time or speed the thesis states as a number for this run, is scored too (`score.py` names
  each quantity).
- Plots are read against their gridlines, with the reading resolution reported. Several runs: their mean.

| Difference from the measured value | Verdict |
|---|---|
| ≤ 3 % | hit |
| ≤ 6 % | partial |
| > 6 % | miss |

**What this tests.** KinematiK's EV standing start (motor limits, power cap, traction, aero) on a second car, a
four-motor EV, with grip from the default tyre. After the W-FS-18 test ran slow by 7.5 to 10.1 %, this asks whether
the launch and grip are slow on a different car too. A logged trace is timed from the first motion, so it does not
test the FSAE staging.
