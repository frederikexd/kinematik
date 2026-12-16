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
