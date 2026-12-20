# A correction that lost: section lift slope and Reynolds number

Two blind tests, on 35 wind-tunnel wings. The first found a bias. The fix was written down and tested blind on a
second report, and by the rule set beforehand it did not win. This note explains the physics behind both results and
what they say about the next step.

## What the vortex lattice assumes

The idea behind KinematiK's vortex lattice wing model is that it replaces the wing with a thin sheet: a camber
surface (the curved middle surface) with no thickness. The sheet is covered in small horseshoe-shaped vortices, each
with a strength. The solver picks each strength so no air flows through the sheet anywhere, and the lift follows from
those strengths. For a 2D slice of an infinitely long wing, this model always gives the same lift slope, 2π per
radian (about 0.110 per degree), from thin-airfoil theory. A real 3D wing has a smaller slope, because air spills
around the tips and the trailing vortices push the oncoming flow down (downwash), so the wing effectively sees a
smaller angle. An important limit is that the model knows nothing about the section's thickness or boundary layer, so
every slice lifts at the rate of a perfect thin plate before downwash.

## What TN 2445 showed

For the TN 2445 blind test, 28 wings were tested at Reynolds numbers of 0.6 to 1.25 million, which is low, roughly
model-aircraft scale. The three flat plates came within −7.8 %, +2.3 % and −0.9 % of the predictions. The
airfoil-section wings read high, the thicker ones more: NACA 0012 (12 % thick) +8.5 %, 23012 (12 %) +10.0 % and 0015
(15 %) +13.0 % (medians). A flat plate and a NACA 0012 with the same plan form measured 19 % apart while the model gave
them one prediction, so the error comes from the section, not the wing shape. The reason is that real air has a
boundary layer, a slow layer stuck to the surface, which grows along the chord and faster on the top (suction) side.
Near the trailing edge it makes the flow leave at a slightly different angle than the model assumes, so the section
lifts less than 2π. As the section thickens, the pressure rise on the rear of the top surface becomes steeper, which
gives a bigger loss. As the Reynolds number increases, the boundary layer thins out, which gives a smaller loss. The
report's authors assumed a section lift-curve slope of 0.099 per degree, about 90 % of 2π.

## Why the fix is not a simple 10 % cut

κ is the real section lift slope as a fraction of the ideal 2π. With a section lift-curve slope of 0.100 per degree,
κ is about 0.912, so the section lifts about 9 % less than a perfect thin plate. A wing's lift slope is limited by two
things: how strongly each slice responds to angle, which κ sets, and the downwash from the trailing vortices, which
eats part of the angle and depends on the aspect ratio (roughly span ÷ chord). These two limits act in series, and the
bigger one dominates. On a long wing the section dominates, so nearly all of the section loss reaches the wing; on a
short or swept wing the tips dominate, so very little does. With κ = 0.912, the 9 % section loss becomes about 7.5 %
on an aspect-ratio-12 wing and only about 1 % on an aspect-ratio-1 wing, which is why a flat cut would be wrong.
Helmbold's relation captures this: a very long wing behaves like its section, and a very short one is set by its span
alone, whatever the section. KinematiK keeps the vortex lattice's own answer for the wing's shape and multiplies its
lift by Helmbold's slope at κ divided by Helmbold's slope at κ = 1, using the lattice's own aspect ratio and sweep
(`suspension/aero/section_slope.py`). On the 45 wings already scored, this took the count from 16 hits and 15 misses
to 26 hits and 4 misses, but that is not a test, because every one of those wings had been seen.

## The blind test it lost

NACA TN 1270 tested seven tapered NACA 44-series wings with aspect ratios of 8 to 12, at Reynolds numbers of 2.9 to
4.3 million, about three times higher than TN 2445. Before the report was opened, both models were registered: the
original vortex lattice and the one with the 0.100 per degree correction. The rule was set in advance: the correction
only wins if it gets more hits and a smaller median error. The original model read 2 to 6 % high (4 hits, 3 partials).
The corrected model read 2 to 5 % low (7 hits), but its median error was 3.84 % against 3.65 %. More hits but a larger
median error, so by the rule set beforehand the correction did not win. The measurements fell between the two models
on every wing: the section loss was real, but at this higher Reynolds number it was about half the size the default
assumed.

## What the wings themselves say

From each wing's measured slope, you can work backwards to the section slope it implies. The seven TN 1270 wings come
out between 0.102 and 0.107 per degree. The lowest are the two wings with the thickest roots (24 %), and the highest
are the thinner roots at the highest Reynolds number. TN 2445, at about a third of the Reynolds number, implied about
0.099. That is the boundary-layer physics showing up in the data: the section loss shrinks as the Reynolds number
rises and grows with thickness. A single default of 0.100 suited the low-Reynolds tunnel it was chosen in and
over-corrected the high-Reynolds one. The two wings with the same plan form but 16 % and 24 % roots measured 3 %
apart, while the default gave them the same value.

| Wing | Root | Reynolds number (million) | Implied section slope (1/deg) |
|---|---|---|---|
| 2.5-8-44,16 | 16 % | 4.32 | 0.1065 |
| 2.5-10-44,20 | 20 % | 3.49 | 0.1061 |
| 3.5-8-44,14.7 | 14.7 % | 4.00 | 0.1053 |
| 3.5-10-44,18.4 | 18.4 % | 4.00 | 0.1049 |
| 2.5-12-44,24 | 24 % | 2.87 | 0.1032 |
| 3.5-12-44,22.1 | 22.1 % | 4.00 | 0.1032 |
| 2.5-8-44,24 | 24 % | 4.32 | 0.1023 |

## What comes next

The next step is a section slope that depends on Reynolds number and thickness, taken from a published correlation
or from section data, and written down before it meets a dataset it hasn't seen. It won't be refitted to TN 1270,
because that would grade the model on its own homework. Until then the correction stays off by default. If a team has
section data at its own Reynolds number, KinematiK takes it directly
(`spec.extra["section_lift_slope_per_deg"]`). The report's own calculation did exactly that and came within 0 to 4 %.
For an FSAE car this matters most: a front wing element at 15 m/s with a 250 mm chord runs at about 250,000 Reynolds
number, far below either tunnel. The section loss there is likely bigger than in either test, which is the strongest
reason to use section data at the car's own Reynolds number.

## Check yourself

1. Why does a flat plate match the lattice while a NACA 0015 reads 13 % high?
2. Why does Helmbold's relation pass almost all of a section loss to an aspect-ratio-12 wing and little to an
   aspect-ratio-1 wing?
3. Why did the uncorrected and corrected models bracket every TN 1270 wing?
4. Why is refitting the default to TN 1270 the wrong move, even though it would make the numbers look better?
5. Roughly what Reynolds number does an FSAE front wing element run at, and what does that suggest about its section
   slope?

Sources: `fsae_suspension/benchmarks/published_naca_tn2445`, `published_naca_tn1270`, `section_slope_hindcast`.
