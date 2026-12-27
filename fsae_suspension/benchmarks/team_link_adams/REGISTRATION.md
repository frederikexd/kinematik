# Registration: front link forces against a team's Adams model

Registered 2026-12-27T03:40:47Z, before the author saw any of the team's Adams numbers.

A Formula Student team sent its front suspension points. KinematiK worked out the force in the six links of one front
corner and on the four wishbone mounts, per 1 kN of vertical, cornering and braking force at the tyre. The team gets its
own link loads from Adams and was asked to hold them back until it had these. The team did not say for certain whether the
pull rod sits on the upright or on the upper wishbone, so both are registered. The team's data, the results and the full
registration are held privately until the team agrees in writing to publish them; this file fixes them beforehand.

| File | sha256 |
|---|---|
| results page sent to the team (PDF) | `7e4fec6514c1ec18092b22c5d05bf33d1e5251c9a4d2e40b9f1fa4eabad6559f` |
| predictions.json | `8131d89e322444361e01febe06f1077074717e9fe984b1a1c4547edd4f5ff7e0` |
| registration.json | `eadfaac0f714e0c95f4dadb0f1bb38e8f5730e480d677ccfbf6843094e7fb0f2` |
| front_loads.py (the run, team data) | `f6d363e420c433c94fa59d009fe82b671bf2fab4d422a2e028c84b85ddbb9b95` |
| suspension points (team data) | `41f9c25e55e62021900b9fab2fa0a7dc37f5f7d328b981b95e979d8c397cff43` |

Model: KinematiK 1.8.1, statics at ride height, wheels straight; every number comes from its own functions. Solver files as they stood at registration:

- `fsae_suspension/suspension/loadpath.py`: `498a579efbf18f8120f72df846683a0c82c3013a41c8092059586c8e08a9b25d`
- `fsae_suspension/suspension/kinematics.py`: `796ed360ea81d1cc7f995b82512243bb5747dd146d5883260823b6e61b54b5f4`
- `fsae_suspension/suspension/link_loads.py`: `762d9a9870cad350d352a6ea9cbf085c82b55060366ce8a0be3aa0e3a1be6ecc`
- `fsae_suspension/suspension/dynamics.py`: `b6293adcc023d25f794d86f76535c14ca57453a6b9587aedec99dc0c4e96d418`
- `fsae_suspension/suspension/compliance.py`: `f30eddbcea98f5bebb211c8b3a17556675ee1bd91866456c583e0ba2c9f35ec3`

Scoring, as registered, per link, for the tyre forces the team's Adams model used: a hit within 5 % or 50 N, whichever is
larger; a partial within 10 % or 100 N; otherwise a miss. The pull rod version scored is the one the team confirms, on that
statement alone, and the upright version if it says nothing more. All six links are reported, misses included. If the team
does not share the tyre forces, nothing is scored. No input is changed after the team's numbers are seen; any later change
is registered with its reason. This compares two calculations, not a measurement.
