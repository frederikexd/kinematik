# A radiator sizing check before the build: Cordoba Racing Team

**Team data:** used only for this check. Only the figures below, approved by the team, are published.

Ignacio Herrera Luna, of Cordoba Racing Team, asked whether the team's radiator could reject its 32 kW target. There
was no supplier rating to go on: the radiator is a Mishimoto X-Line, 3 rows of tubes, louvred fins at 1.59 mm pitch,
with a 349.3 × 339.7 × 54 mm core. The design point: distilled water in at 105 °C and 46 L/min, air in at 45 °C, and
an air flow of 2,500 m³/h, estimated from fan specifications.

His question led to a new KinematiK feature: a radiator design check that works from the core's size alone
(Powertrain tab, "Radiator design check").

## What KinematiK found

| | Result |
|---|---|
| Heat transfer needed for 32 kW | about 1,050 W/°C |
| With the fins treated as plain | about 410 to 435 W/°C, so 18 to 19 kW |
| With the 1.4× a measured plain-fin radiator shed over this rating | 23 to 24 kW |
| Extra the louvres would have to add to reach 32 kW | another 1.7 to 1.8× |
| Most heat the air itself can carry, at full and half the air flow | 46.6 kW and 23.3 kW |

Short version: at that design point the radiator is probably short of 32 kW, and the air flow through the core may
matter as much as the radiator itself. The 1.4× comes from University of Nottingham Racing's measured radiator
([case study](uon-cooling-blind-miss.md)); louvred fins come on top of it, by an amount this check does not model.

One part does not depend on the radiator model at all. With air at 45 °C and coolant at 105 °C, even a perfect
radiator needs at least about 1,700 m³/h actually passing through the core to reject 32 kW. That is an energy
balance.

## What would change it

The same core, one input changed at a time (plain fins × 1.4, as above):

| Change | Heat rejected |
|---|---|
| As designed, 2,500 m³/h | 23 to 24 kW |
| Air flow 1,500 m³/h | 18 to 19 kW |
| Air flow 3,500 m³/h | 26 to 27 kW |
| Core face 30 % larger, air flow growing with it | 29 to 30 kW |
| Core face 30 % larger, same air flow | 26 to 27 kW |
| Coolant in at 110 °C instead of 105 °C | 25 to 26 kW |
| Coolant flow 60 L/min instead of 46 | 24 to 24.5 kW |
| Air in at 30 °C instead of 45 °C | 29 to 30 kW |

So the air flow is the largest uncertainty, a larger core face is the strongest change, running the coolant hotter
helps a little (with the boiling margin at 1.2 bar to watch), and a bigger pump barely helps. The first step
recommended to the team was to measure the air flow through the core.

## What this is and isn't

A design check before the build, not a validation: nothing here has been measured yet. The fin gaps between tubes
(6 to 10 mm, swept), the tube size (1.4 mm inside, 0.3 mm walls) and the 1.4× factor are assumptions, and the louvre
gain is not modelled. The team plans to test the car; if it measures the air flow and coolant temperatures, a
prediction can be locked before the run and scored against them, as in the Nottingham test.

To reproduce it: KinematiK's Powertrain tab, "Radiator design check", or `python -m suspension.radiator_check
--config radiator.json` with the inputs above.

**Credits.** Ignacio Herrera Luna, Cordoba Racing Team, shared the radiator and the design point and asked the question this
check was built for. Credit records his contribution and does not imply endorsement.
