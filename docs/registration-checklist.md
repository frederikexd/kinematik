# Before locking a blind registration: same problem, confirmed

A blind comparison only means something if both sides solve the same problem. One link-load registration locked the
front-right corner while the team's calculator solved the front-left. Both sets of forces balanced their own wheel's
loads exactly, and the comparison missed on every link for a reason no model could fix. The team's files had not said
which corner, and nobody asked. That comparison stays a miss; this step is what changed.

## The four lines

Every registration states these, in a `scope` block in `registration.json`:

| Line | What it must say | Example |
|---|---|---|
| `what` | the quantity predicted, as the team will log or compute it | axial force in each of the six links; the IR sensor's reading |
| `where` | which corner, side and part | front-left, the inside wheel in this turn; the front rotor the working sensor faces |
| `convention` | axes, sign and units | car axes, + tension, N; °C as the sensor reports it |
| `condition` | the state it is predicted at | shock length and steer angle; the load case; the session |

## Ask the team, before the lock

Send the four lines and one question, and wait for the answer:

> Before I lock it, here's exactly what I'll predict, so we're checking the same thing:
> - What: …
> - Where: …
> - Convention: …
> - Condition: …
>
> Does anything here not match what you'll compare?

Record the answer in `scope.team_confirmed`, with the date and the team's own words. If the team cannot answer a line,
the registration says so in that line and scores that uncertainty openly; it is never filled in after the data.

## Check it

```
python -m suspension.registration_scope registration.json
```

It refuses a registration without the four lines and a dated team confirmation. Registrations locked before this
step existed are left as they were.

## Registering from a paper's figures

A paper's plots set the range and origin, not the registration. One registration predicted changes from a
reference position at fixed travels; the thesis plotted other ranges, with axes that did not share the CAD's origin,
and nothing could be scored ([result](../fsae_suspension/benchmarks/published_polito_bench/RESULTS.md)). So a
registration from figures states a rule that works on whatever is plotted: for example, the change of each curve
across its plotted range, with the travel read from the plot's own axis. It also names the source of any geometry
the paper gives twice, and what happens if the two disagree.
