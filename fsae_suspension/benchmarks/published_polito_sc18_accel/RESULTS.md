# Result: the SC18's logged acceleration run, four misses, too fast

**Verdict: 4 misses.** KinematiK reaches each speed 34 to 37 % sooner than the logged car. Registered in commit
`36ce4cf` before the log was read; predictions unchanged (sha256 `186623c5…`, see [REGISTRATION.md](REGISTRATION.md)).

**What was read.** The thesis's "Velocity" plot for the acceleration event (section 5.2, first simulation): the
logged vehicle speed from the team's velocity estimator, the reference speed it names in section 4.2. The trace
starts from standstill, so it is scored. Read from the plot's pixels against its gridlines: 0.03 s per pixel in time,
0.11 m/s per pixel in speed. The first motion is at 4.24 s (the last sample at zero), uncertain by about ±0.03 s.
The thesis states no 75 m time, and the plot is against time, so the distance quantities are not scored.

| From the first motion to | Logged | KinematiK | Difference | Verdict |
|---|---|---|---|---|
| 40 km/h | 1.12 s | 0.70 s | −37 % | miss |
| 60 km/h | 1.64 s | 1.03 s | −37 % | miss |
| 80 km/h | 2.25 s | 1.44 s | −36 % | miss |
| 100 km/h | 3.09 s | 2.04 s | −34 % | miss |

The reading uncertainty, about 0.05 s, is small against differences of 0.4 to 1.0 s.

## What the miss shows

The W-FS-18 test ran 7.5 to 10.1 % **slow**; this one runs about 35 % **fast**. So the launch model's error is not
one shared offset that a single grip or launch default could correct: on these two cars it goes opposite ways.

The thesis itself points at the likely causes here, all outside what the prediction modelled (declared in the
registration):
- **Wheel slip.** The logged speed shows spikes in the first half second, which the thesis reads as heavy wheel
  slip, worst at the front. Its own model needed the tyre's peak longitudinal force scaled to 0.85 to follow it.
  KinematiK's default tyre has more grip than this car found.
- **Torque actually delivered.** The car's control splits torque front to rear and applies traction control; the
  thesis feeds the logged motor torque to its own model for that reason. KinematiK assumed every motor at its limit
  up to the 80 kW cap.

Neither is tuned here. A launch model that only knows a car's limits predicts what the car could do with ideal grip
and control, and the two tests show that can sit well above or below a real run.

## What it means for using KinematiK

For a standing start, the absolute time is not reliable on its own data: two blind tests missed in opposite
directions. Comparing setups on the same car is better supported (the W-FS-18 test got the order of three
gearings right). [Where to trust KinematiK](../../../docs/WHERE_TO_TRUST_IT.md) says so.
