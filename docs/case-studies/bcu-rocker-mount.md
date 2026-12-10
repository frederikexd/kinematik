# Why a rocker mount bulged the chassis: BCU Racing

**Team data:** the team's suspension points, photos and sketches are not published, not stored in the KinematiK
repository and not available on request. They were used only for this check and will be deleted when the work is done.

At a previous scrutineering, a driver jumped on BCU Racing's car to show the suspension travel, and the chassis
deformed at the front rocker mount. The team still had a visible bulge there after trying to hammer it back. Omar Mia,
who works on the team's suspension, suspected the rocker: the pullrod, rocker and damper are not in one plane, so the
mount carries bending as well as force.

## What KinematiK checked

**The rocker, from the team's front corner points.** The pullrod and spring lines sit about 5 to 7° out of the
rocker's plane, and their rocker points are 7.4 mm and 5.8 mm off the bearing mid-plane. So the mount does carry a
bending couple: about 16 to 21 N·m per kN of vertical wheel load, growing into bump. The motion ratio also rises from
0.78 at droop to 2.02 at full bump. This confirmed Omar's suspicion about the couple.

**The mount as built, from the team's photos.** The mount on the car was a 3 mm steel sheet folded into a bracket,
with its flanges about 70 mm apart on an M8 pivot bolt, bolted to the chassis. The chassis is two 1 mm aluminium
sheets with ribbing. At a 3g driver jump (268 kg car and driver, 49% on the front), the rocker pushes on its mount
with about 3.8 kN at full bump: about 2.8 kN outboard, pulling the bracket off the sheet, and 2.5 kN upward, plus a
couple of about 41 N·m.

- The steel bracket had margin: the bearing stress at the pivot bolt is about 110 MPa, roughly half of mild steel's
  yield. That fits the bracket looking undamaged.
- The 1 mm aluminium sheet could not carry a pull of that size out of its plane. That fits the bulge.
- Moving the pullrod and spring points onto the bearing plane would cut the couple by about two-thirds but barely
  change the force pulling on the sheet. So the fix that matters is the load path into the chassis, not the rocker.

The team's chassis technical lead agreed that the sheet, not the bracket, was the weak point. Since then the team has
reinforced the area: a third roll hoop with steel tabs, and a bigger folded steel post on each side for the front
suspension, both carrying the mount loads into stiffer structure. The team's finite-element check of the new mount
passes at 3g bump with a safety factor of 1.5, and they are rerunning it with KinematiK's loads as a check.

## What this is and isn't

The team knew the chassis had bulged before the check was run, so this explains a known failure after the fact. It
is not a blind prediction.

Assumptions: a 3g vertical load for the driver jump, the pullrod on the upper wishbone, ±25 mm of wheel travel, rigid
parts and quasi-static loads. The bracket sizes were read from photos with a ruler. The bearing stress is a hand
calculation from KinematiK's bearing load, and the sheet conclusion rests on its 1 mm thickness, not on a full plate
analysis.

Next: the reinforced mount's first driver jump or scrutineering will show whether it holds.

**Credits.** Omar Mia, BCU Racing, shared the team's suspension points, photos of the mount and chassis, and the
details of the failure, and his reading of the rocker shaped this check. Credit records his contribution and does not imply
endorsement.

The check itself: `rocker_mount_loads` in `fsae_suspension/suspension/actuation.py`, tests in
`fsae_suspension/tests/test_actuation.py`; in the app under Edit suspension geometry → Pushrod & rocker → Rocker
mount loads over travel.
