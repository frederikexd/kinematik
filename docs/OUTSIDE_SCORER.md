# Outside scorers

Every blind test so far was chosen, registered and scored by KinematiK's author. The data were hidden from the
prediction, but the person holding the rules also scored them. An outside scorer removes that: someone with no stake
in KinematiK holds the data and decides the result. One outside-scored test is worth more than many self-scored ones.

## How it works

1. **The scorer picks the test.** A measurement they have and the author has not seen: a rig test, a track log, a
   published dataset of their choosing. Choosing it themselves also removes any selection by the author.
2. **The scorer sends only the inputs** the prediction needs, and keeps the measurements.
3. **The author registers the prediction and pushes it** to GitHub, with the scoring rules: what is compared, and the
   limits for a hit, a partial and a miss. The scorer may set or change the rules before the push, never after.
4. **The scorer checks the push** (the commit is on GitHub, dated before they release anything) and scores it
   themselves, by the registered rules, with their own tools if they prefer.
5. **The scorer's result is published as they write it**, with their written approval of the exact text, misses
   included. If they would rather not be named, the result can say "an outside scorer" and give their role.

Credit records their part and does not imply endorsement. Their data stay theirs: nothing is stored in the repository
unless they agree in writing.

## Where it shows

The scoreboard ([BLIND_TESTS.md](../BLIND_TESTS.md)) has a "Scored by" column. Tests scored by the author say so; a
team that checked the author's comparison is named as checking it, which is not the same as scoring it.

| Test | Outside scorer | Status |
|---|---|---|
| none yet | | |

## Asking someone

The best scorers are people who already hold measured data: a lab or professor with rig tests, a team's data or
vehicle dynamics lead, an engineer at a supplier. A short ask works best:

> I build KinematiK, an open-source FSAE engineering tool, and I test it with predictions pushed to GitHub before the
> data are seen. So far I have scored my own tests, and I'd like someone independent to do it. If you have a
> measurement KinematiK could predict (a rig test, a logged run, a dataset), you would send me only the inputs, I would
> push a prediction and the scoring rules, and you would score it yourself and write the result. A miss gets published
> the same as a hit. It would take you about an hour. Would you be open to that?
