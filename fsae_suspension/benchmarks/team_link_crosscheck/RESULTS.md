# Results: link forces against a team's own load calculator

Scored against the predictions fixed in [REGISTRATION.md](REGISTRATION.md) (registered 2026-12-15T03:41:10Z), by its
rules, per link: hit within 3 % of the team's force or 30 N, whichever is larger; partial within 10 % or 100 N;
otherwise miss. As the team was told when the predictions were sent, this page gives the outcome per link only:
none of the team's numbers and not its name. The predictions were not changed after any of the team's forces were seen.

Links: UF upper front, UR upper rear, LF lower front, LR lower rear, TR tie rod, PR pushrod.

## Round 1: figures for the other front wheel

The team's first figures balanced the front-left wheel's loads exactly; the registration predicted the front right.
Every link misses in both variants. It stays a miss: the registration fixed the corner, and the team had not
explicitly confirmed the corner before the lock. Every registration since states what is predicted, where on the
car, in which convention and at which condition, with the team's dated confirmation (see `suspension/registration_scope.py`).

## Round 2: front right, earlier points

The team's next figures were for the front right; the team then found they came from an earlier set of points than
the ones it had sent.

| Variant | UF | UR | LF | LR | TR | PR |
|---|---|---|---|---|---|---|
| Contact-patch forces in the car's axes | partial | miss | miss | miss | miss | miss |
| Contact-patch forces turned with the wheel | miss | miss | miss | partial | miss | miss |

## Round 3: front right, the points the team sent

The team's corrected figures balance the front-right wheel's loads exactly.

| Variant | UF | UR | LF | LR | TR | PR |
|---|---|---|---|---|---|---|
| Contact-patch forces in the car's axes | hit | miss | miss | hit | miss | hit |
| Contact-patch forces turned with the wheel | miss | miss | miss | partial | miss | hit |

The variant that counts is the one the team states its calculator uses, chosen by that statement alone; it is
**pending the team's answer**, and this page will say which when it comes. Either way the tie rod misses, and so do
the upper rear and lower front.

This compares two calculations on the same inputs, not a measurement on the car.
