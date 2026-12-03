# Checking bump steer before the plug: Edith Cowan University Racing

**Team data:** the team's chassis model, CAD and hardpoint coordinates are not published, not stored in the KinematiK
repository and not available on request. They were used only for this check.

Edith Cowan University Racing (Edith Cowan University, Perth) builds a carbon monocoque with direct-acting front dampers. The pickup
inserts are fixed as soon as manufacturing starts, because the first step is a 1:1 plug of the chassis that the mould
is taken from. Any change to the front suspension geometry has to be settled before then.

KinematiK took the new car's chassis pickups from the team's monocoque model and the outboard points from the technical
director, and solved the front corner over ±25 mm of wheel travel. On a front end designed for zero bump steer, it found
about 2° of toe change. The team's own analysis had found a similar amount.

KinematiK then worked out two ways back to near zero with little change to camber gain, caster or kingpin inclination,
packaging permitting: the rack about 8–9.5 mm lower, or the tie-rod outer on the upright about 11–14 mm higher, or a
split between the two, and sent them to the head of chassis. Only the rack option can affect the chassis inserts; the
tie-rod outer is an upright change. The technical director then reworked the front points himself. On his current
points, which are not yet final, KinematiK finds the toe change within 0.05° over ±25 mm, roughly matching the technical
director's own analysis. The final points will be run the same way before the plug.

The force and mode (tension or compression) in each wishbone member, for the pickup inserts and crush bushes, will be
run on the final geometry once the front damper mount is set.

**What went wrong along the way.** The first report combined chassis points from the 2023 car with outboard points from
the new car. The two used different height references, which produced 8.6° of bump steer that was not in either car.
It was corrected openly. The rerun used one coordinate frame and one car, and the input file was sent with the results
so the team could check every point themselves.

**What the check can't do:** say which fix to choose. That depends on packaging, steering feel and the team's own
targets. It is also a rigid-body result: compliance in the links and mounts is not included.

**Credits.** River Jones (Head of Chassis) and Keagan Watts (Technical Director), Edith Cowan University Racing, shared the chassis model,
hardpoints and their own analysis, and their feedback shaped the bump-steer check. Credit records their contribution
and does not imply endorsement.

The check itself: the Kinematics module (bump steer over wheel travel) in `fsae_suspension/suspension/kinematics.py`;
in the app on the Kinematics tab.
