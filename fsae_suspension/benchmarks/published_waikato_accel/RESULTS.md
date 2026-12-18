# Result: W-FS-18 standing starts, three misses, order right

**Verdict: 3 misses.** KinematiK's 75 m times are 7.5 to 10.1 % slower than the measured runs. The order of the three
gearings is right (Spearman 1.0). Registered in commit `0e383a3` before the results were read; predictions unchanged
(sha256 `1876f89f…`, see [REGISTRATION.md](REGISTRATION.md)).

**What the thesis reports.** Figures 55 to 57 are MoTeC timing tables: the "acceleration track" time of every run
on four test days, for the 48, 44 and 39-tooth rear sprockets (none are reported for 42 and 46). The thesis does not say
where the timed segment starts, so by the registered rule each time is scored as a 75 m run from rest. None of the
runs is described as aborted or compromised: the 48-tooth runs with wheelspin or short shifting, and the 39-tooth run
just before the exhaust snapped, are runs as driven, so all are in the means.

| Rear sprocket | Runs | Measured mean | Fastest – slowest | KinematiK | Difference | Verdict |
|---|---|---|---|---|---|---|
| 48 | 6 | 4.500 s | 4.405 – 4.589 s | 4.836 s | +7.5 % | miss |
| 44 | 6 | 4.379 s | 4.345 – 4.444 s | 4.759 s | +8.7 % | miss |
| 39 | 7 | 4.245 s | 4.035 – 4.316 s | 4.672 s | +10.1 % | miss |

Even the slowest measured run of each gearing is faster than KinematiK's prediction.

## What could explain it (not tested, not tuned)

The model is too slow by a similar margin with every gearing, so the cause is something they share, not the
ratios. Candidates, each declared in the registration as an assumption:

- **Grip.** μ = 1.4 is KinematiK's default, not this car's Hoosier R25s on a warm track. A launch limited by grip is
  slower in proportion.
- **The launch.** The model holds the engine at peak-torque rpm (5043) while the clutch slips. The thesis says the
  driver launched at higher rpm with the 39-tooth sprocket.
- **The timing.** If the timed segment starts after the car has begun to move, every measured time is shorter than
  a true 75 m from rest. The thesis does not say.

Changing any of these now, to match these runs, would be tuning to this data. A change, if one is made, is a separate
commit and is scored on runs it has not seen.

## After this result

Added in a later commit, after this test, and not scored against it:

- **The staged start.** Formula SAE stages the car 0.30 m behind the start line and starts the clock as it crosses
  the line (FSAE Rules 2024, D.9.2.3), so an official 75 m time includes a short roll. `simulate_launch` (and the EV's
  `acceleration_time`) now take `staged_m` for that; it defaults to 0, so every existing result, this registration's included, is unchanged.
  With 0.30 m the same model gives 4.42, 4.51 and 4.59 s for the 39, 44 and 48-tooth sprockets. That is shown for
  information only: the thesis does not say how its runs were staged or timed, and a rule that would have scored
  better is not swapped in after the data.
- **A launch above the redline.** The default launch rpm (9000) made no torque on an engine whose limiter is lower,
  such as this one, so the car never moved. The launch is now held at the redline, with a warning.

Grip and the launch rpm stay as declared. Testing either needs runs the model has not seen.
