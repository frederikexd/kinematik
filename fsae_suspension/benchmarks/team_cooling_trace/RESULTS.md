# Result: coolant temperature over a track run of a team's car

Compared after the registration in `REGISTRATION.md` (predictions sha256 `9c60d2c9…e8ceb1c8ac`, committed
2026-12-14 17:33 UTC and pushed before the team sent any logged temperature).

**What was logged.** The team's logger recorded one of the three registered runs: Time_s 9180–11039, 31 minutes.
The other two (Time_s 11558–13072 and 18533–20311) were not logged and are not scored. The logger's clock was lined up
with the power trace by the team: Time_s 9180 is 703 s into the logger file. Scored at every logged sample (10 Hz,
18,590 samples) against the radiator-inlet sensor, the prediction interpolated linearly in time, as registered, with
`python -m suspension.coolant_validation`. Run on the registered inputs, it reproduces the registered prediction to
within 0.001 K.

| Metric | Predicted | Logged | Difference | Verdict |
|---|---|---|---|---|
| Peak radiator-inlet temperature | 28.8 °C | 17.0 °C | +11.8 K | **miss** (hit ≤ 3 K, partial ≤ 6 K) |
| RMS difference over the run | | | 8.7 K | **miss** (hit ≤ 3 K, partial ≤ 5 K) |

Two misses. Moving the alignment 30 s either way changes the RMS by under 0.1 K and the peak difference by under
0.1 K, so neither verdict depends on it. The logged coolant started at 10.85 °C against the registered 10.0 °C (the
team's "starts at ambient"); starting the prediction at 10.85 °C changes the peak difference by under 0.1 K. The
logger's ambient channel read between −6.9 and 94.8 °C during the run and was not used; the registered 10 °C stands.

The prediction rises 18.8 K over the run; the logged coolant rises about 6 K.

**Where the miss seems to come from (looked at after scoring; not part of the result, and nothing was changed).**
The team logs the coolant at the radiator inlet and outlet. At rest the outlet sensor reads 0.62 K above the inlet;
while running it reads 0.65 K above. Taking the rest reading as the sensors' offset, the coolant shows no measurable
drop across the radiator. Shedding the registered heat, about 280 W on average (11.65 % of battery power from the
team's 95 % inverter and 93 % motor efficiency, times the declared 85 % reaching the coolant), would take a drop of
about 0.94 K at 4.3 L/min of water. So little heat was reaching the coolant, and a stronger radiator cannot explain
the miss: it would show a larger drop, not none. A hindcast, run only to locate the error, with the same command and
the registered heat cut to 35 % (coolant fraction 0.2975): peak −0.4 K, RMS 0.4 K.

So the main error is the heat reaching the coolant, not the radiator rating from geometry.
Battery power also feeds the low-voltage system, and the motor and inverter lose heat through their housings to air
at 10 °C; an efficiency-based heat estimate counts all of that as heat into the coolant.

**What this shows.** On one run of one car, a heat load estimated from battery power and component efficiencies
over-predicted the coolant temperature rise about threefold. It does not test the radiator rating on its own, since
the logged radiator drop is within the sensors' offset. The thermal mass was the team's own figure, so it is not an
independent part of the test. Any change to the heat estimate will be registered with its reason before it is scored
on another run.
