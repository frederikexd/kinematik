# Blind registration: radiator heat rejection from a UNT thesis (Checketts 2014)

Registered 2026-12-20T05:07:00Z. Source: Checketts, "Microchannel Radiator: An Investigation of Microchannel Technology
with Applications in Automotive Radiator Heat Exchangers", MS thesis, University of North Texas, 2014.

**What was seen.** By the registrant: the abstract only. By the repository owner, before registering: the setup and
geometry chapter only, to check that the core dimensions, tube count, fin pitch and measured heat rejection at stated
conditions are there. No result has been seen by the registrant.

**The protocol is the one registered for the IJHT radiator** (`../published_ijht_fsae_radiator/REGISTRATION.md`):

- **A, from the core geometry** (`radiator_geometry.ua_from_geometry`, then `cooling.radiator_heat_w`): at least 80 %
  of points within 30 % to pass.
- **B, scaling with air flow** (UA at the middle air flow, the others with `cooling.ua_at_flow`): needs 3 or more air
  flows on one radiator; every point within 10 % to pass.

Two rules added for this thesis, fixed now: a microchannel tube with several ports is one channel (the tube count,
the port height, the tube depth less two walls; the webs between ports are ignored, which understates the water-side
area), and the fin count is the core width over the fin pitch if only the pitch is given. Each radiator tested is
scored on its own. Declared limits as before (rig not car, plain-fin model reads low on louvred fins) plus the
multiport simplification. No input is chosen after the results are seen; no change to either model.

| File | sha256 |
|---|---|
| registration.json | `123f1957e81638b99b4932dd70996f7de391d5704272e848fae575e3038e114f` |
| fsae_suspension/suspension/radiator_geometry.py | `0bd2ab1e25ac8b63a8cd8cd37d7a69a0f171d885307cdac793a088a03f6647e8` |
| fsae_suspension/suspension/cooling.py | `0a36d38e5423db934f3e34edaa409344565d42f456524e1102ee8db4ce0b37b3` |
