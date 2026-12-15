# Registration: link forces against a team's own load calculator

Registered 2026-12-15T03:41:10Z, before the team shared its calculator's link forces.

A US Formula Student team sent its OptimumK hardpoints, its contact-patch forces and moments for every load case it
runs, and, for the chosen case, the shock and steering values its in-house MATLAB load calculator solves at. It held
its calculator's link forces back. KinematiK predicted the axial force in the six links of the front-right corner for
one case, combined braking and cornering at 35 mph, at the team's deflected and steered position. The team's files
did not say whether the contact-patch forces are in the car's axes or the steered wheel's, so both are registered;
the one scored is the one the team states its calculator uses, chosen by that statement alone. The team's files, the
predictions and the full registration (inputs as read, assumptions, scoring) are held privately until the team
agrees in writing to publish them; this file fixes them before the comparison.

| File | sha256 |
|---|---|
| registration.json | `9975df74cecf0a7f6a02ebfdc19faffc8ab0fb774a2cf3bbcc3b958611305533` |
| predictions.json | `25ef697b3a76a25e30dcd869bf90a50372e2fa218332a11ca858da1b2659b5b0` |
| front hardpoints (team data) | `a62897e4c11eea86653e0da535de481294edc999bbd400f4bbb651d3f746a3d5` |
| load cases (team data) | `14a72f97e367e3d784abcf301e6402ea62ef7a3502d916fb0cd654b5ae78f5d9` |

Model: KinematiK 1.7.14, with the pushrod aimed at the rocker as it has turned at the deflected position (the fix in the commit before this one). Solver files as they stood at registration:

- `fsae_suspension/suspension/loadpath.py`: `498a579efbf18f8120f72df846683a0c82c3013a41c8092059586c8e08a9b25d`
- `fsae_suspension/suspension/kinematics.py`: `a734c3a267c4f32c2063b0616ae1cac18a6d466deb976ada4ee60ad9d3c0c052`

Scoring, as registered, per link: a hit within 3 % of the team's force or 30 N, whichever is larger; a partial
within 10 % or 100 N; otherwise a miss. All six links are reported for both variants, every miss included. Declared
readings: the team's shock value (7.779 in) is the shock's length at that position, 0.445 in shorter than the
8.224 in the points give at rest; the 5.744 deg steering angle is the right road wheel turned toward the turn
centre. No input is changed after the team's forces are seen; any later change is registered with its reason.
This compares two calculations on the same inputs, not a measurement.
