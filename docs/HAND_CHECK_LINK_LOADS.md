# Check a tie-rod force by hand

A tie-rod force can be checked with a pencil, with no software: KinematiK's, a team's spreadsheet, or a commercial
tool's. It takes one cross product and one division. `suspension/statics_check.py` does the same sum in code, and its
tests hold KinematiK's solver to it on every load and position they try.

## Why it works

The upright meets the rest of the car at four places: the upper ball joint, the lower ball joint, the tie-rod outer
joint and the tyre. A ball joint carries force but no moment. So take moments about the line through the two ball
joints, the kingpin axis: the forces at both ball joints pass through it and drop out. That removes all four wishbone
legs, and also a pushrod or damper that is mounted on a wishbone, because it reaches the upright through a ball joint
too. What is left is the tie rod and the loads at the wheel:

    tie-rod force x lever  +  moment of the wheel loads about the axis  =  0

A pushrod mounted on the upright itself does not pass through the axis; then its force enters the sum as well.

## The steps

Axes: x rearward, y outboard, z up; mm and N. Tension is positive.

1. **The axis.** k = unit vector from the lower to the upper ball joint.
2. **The wheel loads' moment.** M = ((patch − lower ball joint) × F) · k, plus the aligning torque Mz times k's
   z-part, plus any hub moment along k. F is the force from the ground on the tyre, at the contact patch.
3. **The tie rod's lever.** u = unit vector from the tie-rod outer joint to the inner one; lever =
   ((tie-rod outer − lower ball joint) × u) · k.
4. **The force.** T = −M / lever.

## Worked example: KinematiK's default front corner, at ride height

Points, mm: lower ball joint (−5, 575, 110), upper ball joint (12, 540, 300), tie-rod outer (90, 560, 150), tie-rod
inner (100, 230, 160), contact patch (0, 605, 0). Load: 1000 N braking at the patch (brakes on the upright, so
x = +1000, rearward), 1500 N lateral toward the car (y = −1500), 1500 N vertical, and −20 000 N·mm aligning torque.

1. Axis: (17, −35, 190), length 193.94 mm, so k = (0.0877, −0.1805, 0.9797). It meets the ground at
   (−14.8, 595.3, 0): 9.7 mm scrub radius and 14.8 mm mechanical trail.
2. Patch − lower ball joint = (5, 30, −110). Moments about the axis, N·mm:

   | Load | Moment about the axis |
   |---|---|
   | Braking, 1000 N | −9 539 |
   | Lateral, −1500 N | −21 810 |
   | Vertical, 1500 N | +5 298 |
   | Aligning torque, −20 000 N·mm | −19 593 |
   | **Total** | **−45 645** |

3. Tie rod: (10, −330, 10), length 330.3 mm, u = (0.0303, −0.9991, 0.0303). (Tie-rod outer − lower ball joint) × u =
   (39.51, −1.67, −94.46), and its dot product with k gives a lever of −88.77 mm.
4. T = −(−45 645) / (−88.77) = **−514.2 N**, compression.

KinematiK's full solver gives −514.2 N for the same corner and load.

## Using it on someone else's numbers

If a tie-rod force does not react the moment the wheel loads put about the kingpin axis, something upstream is off:
the wrong corner, an old set of points, the braking force applied somewhere other than where the brakes put it, or a
sign. Check the force balance first: the six link forces on the upright, added to the wheel's load, should sum to
zero. If they do, the links solved the right wheel, and a tie rod that fails the kingpin sum points at the moments.

In code: `statics_check.check_tie_rod(kin, state, load, tie_rod_N)` for the kingpin sum and
`statics_check.force_balance_residual_N(load, forces)` for the force balance.

What this checks is the statics on the given geometry. It does not say the geometry, the loads or a built car are
right; that needs the car's real points and a measurement, such as strain gauges on the links.
