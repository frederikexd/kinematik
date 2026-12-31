# The bench test that changed how KinematiK predicts radiators

Rubén Abad Tarifa (Head of Aerodynamics & Thermal Management, UMA Racing Team, Universidad de Málaga) and his team
measured how much heat a radiator gives off on their own bench, with water flowing through it and air blown across it. It
was a blind test: he kept the result to himself until KinematiK had made its prediction.

**The result was a miss.** From the radiator’s size alone, KinematiK predicted 1.35 to 2.7 times the measured heat. The
range is that wide because the measured air speed, about 1.5 m/s, lay between two of the predicted speeds, 1 and 2 m/s.
Rubén’s team’s own model, calibrated with CFD, was within 2 to 21%.

**Then it missed the other way.** On a published car radiator with plain fins, KinematiK predicted about half the measured
heat transfer. Too high on one and too low on the other meant that the size alone was not enough.

**What changed.** KinematiK now calls a prediction from size alone a rough one. The better way is to measure the radiator
at one air speed, or two, and let KinematiK predict the others.

| Blind test on published data | Starting from | Result |
|---|---|---|
| Car radiator with louvered fins | One measured point | 3 of 3 within 10% |
| Car radiator with plain fins | Two measured points | 6 of 6 within 5% |

**What this does not show.** Both tests were done in a laboratory. The new method has not been tested on Rubén’s radiator,
because this result covers only one air speed, or on a student race vehicle.

**Credits.** Rubén Abad Tarifa and UMA Racing Team shared the bench data for this test. This does not mean they endorse
KinematiK. Only the figures above, approved by them, are published.
