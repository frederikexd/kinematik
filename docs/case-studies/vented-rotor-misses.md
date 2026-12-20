# Misses on vented brake rotors, a blind pass, and what changed

KinematiK's brake model was built for solid FSAE rotors. In one evening it was tested on vented car discs: a home run
that could not count, a miss on a published chart, a fix that then missed the next chart, and a blind test on a
second disc that KinematiK passed and the fix failed. This page records what was predicted, how each test was run, what went wrong in the
tests themselves, and what changed in the code.

## 1. A home cooling run that was not blind

**The test.** A used 285 mm vented rotor (54 radial vanes, 6.0 kg) was warmed in water, stood on edge leaning against
a doorframe and logged with a probe while it cooled in still room air. Two predictions of its half time (the minutes for its excess temperature
over the room to halve) were written down first: 21.5 and 26.9 minutes for the conditions of the run
([registration](../../fsae_suspension/benchmarks/home_rotor_cooling/REGISTRATION.md)).

**What went wrong.** The push of the registration had failed, so nothing was public before the run: it is not a blind
test. The rotor also came out of the water bag wet, and evaporation took heat it should not have. The logged half time
was about 5 minutes. In the first 5 minutes the rotor lost about 90 W; KinematiK's model allows about 20 W from
still-air convection and radiation at those temperatures, and even generous assumptions give under 50 W. Evaporating
roughly 6 to 9 g of water from the wet surface covers the difference. (An earlier version of this page said 40 W and
11 g; 11 g is what it would take to carry all of the heat, not the difference. Corrected 2026-12-20.)

**What it shows.** Nothing reliable about the model. It changed the procedure: the rules for a second run, pushed and
checked on GitHub before it, require a dry rotor heated without water, scoring from 3 minutes after setup, and the
probe under foil on bare iron.

## 2. A published chart, predicted before it was viewed

**The test.** Tirovic, Topouris and Sherwood (Cranfield, 2020) measured the convection of a vented 288 mm Lotus Elise
disc on a rig. The paper's text had been read, so this is not a blind test of the paper, but its still-air chart
(Figure 7) had not been viewed when KinematiK's prediction was pushed
([registration](../../fsae_suspension/benchmarks/published_cranfield_fingered_hub/REGISTRATION.md)).

**The result.** With the disc's wetted area, KinematiK predicted about half the measured convection at every speed;
with its default area, about a seventh ([result](../../fsae_suspension/benchmarks/published_cranfield_fingered_hub/RESULTS.md)).
The trend with speed was right and the level was not: a flat spinning disc does not count the air the vanes pump
through the channels, and the default area is a solid rotor's.

## 3. A fix, tested on a chart it had not seen

**The fix.** A vented-disc model (`suspension/vented_disc.py`) splits the disc into its outer surfaces and its vane
channels, with one constant fitted on Figure 7. Fitted points cannot validate a fit, so its prediction of the same
disc in a cross flow (Figure 9, not viewed) was pushed first
([registration](../../fsae_suspension/benchmarks/published_cranfield_fingered_hub/REGISTRATION_FIG9.md)). An earlier
attempt at this work was cut off by a session restart; its files were checked before the push, and whether that
attempt had viewed Figure 9 cannot be shown.

**The result.** It missed: 9 of 18 points within 30 %, against 80 % needed. It was close when the disc spun three
times faster than a wheel would at that air speed, and about half the measurement when it turned like a wheel. It
credits only the spin for the air through the channels, but air blowing across a vented disc also drives air through
them. KinematiK's existing model was about 30 % low everywhere ([result](../../fsae_suspension/benchmarks/published_cranfield_fingered_hub/RESULTS_FIG9.md)).

## 4. A blind test on a second disc: KinematiK passes, the fix fails

**The test.** A pin-vented, anti-coning disc measured spinning in still air on the same lab's rig (Mingozzi et al.,
Cranfield 2023).
This time the protocol was pushed and checked on GitHub before the paper was opened; only its abstract had been seen
([registration](../../fsae_suspension/benchmarks/published_cranfield_pin_disc/REGISTRATION.md)). The vented-disc model
had first been refitted on both Lotus charts to credit the cross flow through the channels.

**The result.** KinematiK's existing convection passed: 16 of 16 points within 30 %, 9 to 17 % low. The vented-disc
model missed all 16, 58 to 76 % high
([result](../../fsae_suspension/benchmarks/published_cranfield_pin_disc/RESULTS.md)). This disc draws its air through a
narrow gap and pumps little, so its channels add little; the model's constants carry the Lotus disc's curved vanes,
which pump a lot. How much the channels add depends on the vent design, and one fitted disc cannot set it for others.
One gap in the protocol: it fixed no default for the disc's thickness or pin count, which the paper does not give.
Across 80 combinations of them the vented model is never within 30 % (47 to 113 % high), and KinematiK's model does
not use them, so neither verdict depends on the choice.

## What changed in the code

- **Rotor wetted area from a ruler** (`suspension/rotor_area.py`, in the Brakes panel): works out a solid or vented
  rotor's wetted area from its dimensions, gives the area factor to enter, and warns when the panel's factor credits
  too little surface. On the Lotus disc the default credited about a third of the area; entering the right factor
  removes that part of the sevenfold error. The rest, about half, is air the vanes pump, which no area fixes.
- **The vented-disc model** stays an option, not a default, and says in its own documentation that it failed in cross
  flow and on another disc. KinematiK's brake model is unchanged.
- **For users:** with the right wetted area, KinematiK's convection was within 17 % on a pin-vented disc and about half
  the measurement on a curved-vane disc. On a vented rotor its temperatures read high, the safe side for a brakes
  check, by an amount that depends on how well the disc pumps air.

## What changed in the method

- **Push, then check the push.** A registration counts only once it is on GitHub; it is now checked there before any
  data is opened.
- **Abstract first.** Two of these tests could only be partly blind because the full paper was read before
  registering. Now only a source's abstract and the inputs the prediction needs are read before registering; its
  results are read only after the registration is on GitHub.
- **Dry and settled.** For a home cooling run: no water on the rotor, a settling period before scoring, and the probe
  on bare iron.

## Next

A vented-disc correction has to depend on how well a disc pumps air (vane shape, inlet gap, back- or front-vented),
not on one fitted disc, and be tested blind on a third design before it is used. The home rotor's second run, under the
rules already pushed, checks a parked vented rotor, which none of these tests did.
