# Blind registration: gauged suspension links on a team's car

Registered 2026-12-09T18:14:33Z, before any gauge data exists.

A Formula Student team will strain-gauge suspension links on its car. KinematiK predicted
the axial force in each gauged link from the team's geometry and setup: per 1 kN of tyre
load, and at steady cornering and braking g. The team's inputs, the predictions and the
full registration (assumptions and scoring rules) are held privately until the team agrees
in writing to publish them. This file fixes them before the runs: anyone can later check
the published files against these checksums.

| File | sha256 |
|---|---|
| registration.json | `92102921063bcb9f857e12de94fd80ef0713d1206238a0b5a8ddaffee4c4e14f` |
| predictions.json | `75239c96fcdd873669f9badce2c4e6eb35f670ab65a3d43a4f0d9ce767f94b47` |
| inputs.json (team data) | `17bd0790021f5d1ba33689e66094909e65c1173bbeae3517ac3d3587dedfdead` |

Model: KinematiK 1.7.13. Solver files as they stood at registration:

- `fsae_suspension/suspension/loadpath.py`: `dbab8b278aa1329f036cabc890f39dd130301a72faf92519a0149b373307b493`
- `fsae_suspension/suspension/kinematics.py`: `d3b33890977e1acaa48cc25d88f2cf74afadeae3b9fd55f46c56b354b7cf40ad`
- `fsae_suspension/suspension/dynamics.py`: `737a7bfa24d51ecb189f0bb06db3a74a8d563bab759332e7d87ad16b23659f8f`

Scoring, as registered: a point passes if it is within 20% of the prediction or 150 N,
whichever is larger; the test passes if at least 80% of scored points pass. Every point
is reported, misses included. No tuning against this data: any change is registered with
its reason before the next set of runs, which is then scored blind.
