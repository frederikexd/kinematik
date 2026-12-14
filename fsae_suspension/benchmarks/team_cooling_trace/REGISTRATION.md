# Blind registration: coolant temperature over three track runs of a team's car

Registered 2026-12-14T17:20:45Z, before any logged coolant temperature was received.

A UK Formula Student team logged battery power, vehicle speed and coolant temperature on a test
day. It sent the power and speed, its loop (one pump, motor, inverter and radiator, no fan, pure
water at 4.3 L/min, sensor at the radiator inlet), the radiator's core geometry, its thermal mass
and the ambient (10 °C), and held the temperatures back. KinematiK predicted the radiator-inlet
coolant temperature over the three longest runs of the day, each starting at ambient. The radiator's
UA comes from the core geometry (`radiator_geometry.ua_from_geometry`), not from the team's model;
the thermal mass is the team's own figure, which comes from a model the team has been adjusting to
its track data, so it is shared, not independent. The team's inputs, the predictions and the full
registration (assumptions and scoring rules) are held privately until the team agrees in writing to
publish them. This file fixes them before the comparison: anyone can later check the published files
against these checksums.

| File | sha256 |
|---|---|
| registration.json | `b50f16f241b867560cab17f334bfc4ef41ba629b6c04bc13f24c1b01188502eb` |
| predictions.json | `9c60d2c900c4c05df051aaf1d54ad6e29ef82c1032882e95e66723e8ceb1c8ac` |
| inputs.json (team data) | `d3192002e70c4982ac04f833a9ff4f5fa2cdfdf25294b7a84d3f7778bbd18543` |
| power and speed trace (team data) | `9f3fcb8757e55f4c3839a7ac2e854ba9685fae0b7ca5ebc979dd3c04543b25b5` |

Model: KinematiK 1.7.14. Solver files as they stood at registration:

- `fsae_suspension/suspension/cooling_transient.py`: `9a05125a65e70d73e8c934540ff5ea2eb60e5e665429291f1207851510a15469`
- `fsae_suspension/suspension/radiator_geometry.py`: `0bd2ab1e25ac8b63a8cd8cd37d7a69a0f171d885307cdac793a088a03f6647e8`
- `fsae_suspension/suspension/cooling.py`: `0a36d38e5423db934f3e34edaa409344565d42f456524e1102ee8db4ce0b37b3`

Scoring, as registered, for each run on its own: the predicted peak is a hit within 3 K of the
logged peak and a partial within 6 K; the RMS difference over the run is a hit within 3 K and a
partial within 5 K. Every run and metric is reported, misses included. Declared assumptions: air
speed at the core equals vehicle speed (the team's wind tunnel found them almost the same); 85 % of
the motor and inverter loss (95 % inverter and 93 % motor efficiency, the team's figures) reaches the
coolant; fin thickness 0.1 mm. No tuning against this data: any change is registered with its reason
and scored on a new run.
