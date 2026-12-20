# Blind registration: an FSAE radiator's measured heat dissipation (IJHT 2021)

Registered 2026-12-20T04:42:00Z, before the paper was opened. Source: "Heat Dissipation Characteristics of a FSAE
Racecar Radiator", International Journal of Heat and Technology 39(5) 2021 1667-1672.

**What was seen:** the search-result abstract only (a radiator test rig replicating field conditions, measuring the
heat dissipated). No figure, table or number from the paper.

**Why.** KinematiK's blind coolant test on a car (University of Nottingham Racing) missed, and the miss pointed at the
radiator shedding about 1.4 times its core rating. A rig test with measured heat rejection checks the radiator model
on its own.

**Scored:** every measured heat dissipation the paper reports as a number or in a chart readable to 15 %, with the
conditions to run the models. Simulated or calculated values are not scored. Two paths, each scored where the paper
allows it:

- **A, from the core geometry:** `radiator_geometry.ua_from_geometry` then `cooling.radiator_heat_w` (both fluids
  unmixed). Needs the core's height, width, depth, tube count and fin density; if any is missing, path A is not
  scorable. Passes with at least 80 % of points within 30 % (the share within 15 % is reported).
- **B, scaling with air flow:** UA solved at the middle measured air flow, the others predicted with
  `cooling.ua_at_flow`. Needs 3 or more air flows on one radiator. Passes with every point within 10 %, the limit of
  KinematiK's earlier blind radiator test.

**Inputs, fixed now.** Air mass flow as stated, else air speed x face area x density at the inlet temperature;
coolant mass flow as stated, else volume flow x density. Unstated details take defaults fixed here: 0.3 mm tube wall,
0.1 mm fins, one fin row per gap, 1.5 mm tube inside height, tube inside depth the core depth less two walls,
aluminium. Path A uses water properties; a glycol mix is recorded as a limit. No input is chosen after the measured
values are seen; where text and a table disagree, the table is used.

**Declared limits.** A rig blows uniform air through the core, so a pass would not cover a radiator on a car. The
model treats fins as plain plates: louvred fins, if the paper's radiator has them, will read low. No change to either
model against this paper.

| File | sha256 |
|---|---|
| registration.json | `7f41b471db9bfd64dee5c7ad379b7559f7b8b8fbb9bea71c50cf68349a54cf82` |
| fsae_suspension/suspension/radiator_geometry.py | `0bd2ab1e25ac8b63a8cd8cd37d7a69a0f171d885307cdac793a088a03f6647e8` |
| fsae_suspension/suspension/cooling.py | `0a36d38e5423db934f3e34edaa409344565d42f456524e1102ee8db4ce0b37b3` |
