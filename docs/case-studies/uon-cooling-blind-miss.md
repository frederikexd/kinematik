# A blind coolant prediction that missed: University of Nottingham Racing

**Team data:** the team's power and speed trace, radiator details and logged temperatures are not published, not
stored in the KinematiK repository and not available on request. They were used only for this test.

Echo Newbery, cooling lead at University of Nottingham Racing, has been correlating his own Simulink cooling model against track data.
He offered a blind test of KinematiK's cooling model: he sent the battery power and vehicle speed from a test day,
the cooling loop (one pump, motor, inverter and radiator, no fan, pure water at 4.3 L/min, the sensor at the radiator
inlet), the radiator's core geometry, the loop's thermal mass and the ambient temperature (10 °C), and kept the
logged coolant temperatures back.

## What was predicted

KinematiK predicted the radiator-inlet coolant temperature over the three longest runs of the day, each starting at
ambient. The radiator's heat transfer came from its core geometry, not from the team's model. The prediction and the
scoring rules were registered with public checksums before any logged temperature was received:
[registration](../../fsae_suspension/benchmarks/team_cooling_trace/REGISTRATION.md).

## Result

The logger caught one of the three runs, so one run was scored. It missed on both registered metrics:

| Metric | KinematiK | Logged | Difference | Limit for a hit | Result |
|---|---|---|---|---|---|
| Peak | 28.8 °C | 17.1 °C | +11.6 K | 3 K | miss |
| RMS over the run | | | 8.1 K | 3 K | miss |

Shifting the alignment between the power trace and the logger by ±30 s changes neither result (peak difference
+11.6 K, RMS 8.1 to 8.2 K). The logger's two sensor columns were labelled the wrong way round; the team confirmed
which one is the radiator inlet, and that is the one scored. Against the other column, the result is also two
misses (peak +11.8 K, RMS 8.7 K). Echo's own model, correlated to his track data, tracked the log far better than
this blind prediction did.

## What the miss showed

- **Less heat reached the coolant than assumed.** The prediction assumed about 10 % of battery power reached the
  coolant (85 % of the motor and inverter loss, from the team's efficiencies). The logged temperatures suggest about
  5 %.
- **The radiator rejected more heat than its geometry rating.** About 1.4 times what the core-geometry rating gave.

Echo pointed to a likely cause of the first: the motor is filled with potting compound, which conducts heat poorly,
so much of the motor's heat stays in the motor over a run instead of reaching the coolant. He found the same when
correlating his own model, where it was the main reason he first over-predicted temperature.

Both point to where the model needs work: how much of the drivetrain loss reaches the coolant within a run, and the
radiator rating for this kind of core.

The miss was on the conservative side: the prediction was too hot, not too cool. As Echo put it, that matters less
for a first-pass check of whether a system will cope, which is what KinematiK's quick setup from a few inputs suits.
His own model is built to optimise the package as close to the measured temperature as possible, which took over a
month of physical tests and much more detailed component data. The two answer different questions; this test
still counts as a miss against the limits registered beforehand.

## What this is and isn't

A blind prediction for one logged run, scored against the rules registered before the data was seen, and missed.
The thermal mass was the team's own figure, from a model the team has been adjusting to its track data, so it was
shared rather than independent. Air speed at the core was taken as the vehicle speed, which the team's wind-tunnel
testing supported. The two findings above come from this one run and are not yet tested on another.

Next: build both findings into the model and lock a new prediction for a run it hasn't seen, scored the same way.

**Credits.** Echo Newbery, University of Nottingham Racing, shared the data, held the temperatures back for a blind test and checked the
comparison. Credit records his contribution and does not imply endorsement.
