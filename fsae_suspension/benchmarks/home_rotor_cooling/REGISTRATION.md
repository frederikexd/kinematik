# Blind registration: a vented rotor cooling in still air

Registered 2026-12-20T03:16:00Z (predictions computed at 00:46 UTC, pushed with this file). Applies to run 2 under the
rules of `registration_run2.json`; run 1 came before any push and is not a blind test (below).

A used 285 mm vented car rotor (54 radial vanes, 6.0 kg) is warmed with dry heat, rested in a towel, stood upright on
edge against a thin support and left to cool in still room air, with a probe taped to bare iron on one face. The
predicted quantity is the half time: minutes from t = 0 until the rotor's excess temperature over the room has halved.

At these temperatures radiation carries about two thirds of the heat, so this checks KinematiK's whole heat loss at
standstill, not convection alone. Two predictions are registered; they differ only in the area that radiates:

- **as_is**: KinematiK's lumped rotor today, with convection and radiation both over the whole wetted area (0.265 m²).
- **envelope**: radiation only from the outer surfaces (0.181 m²), because the vane channels mostly radiate into each
  other.

Both use KinematiK's standstill convection coefficient over the wetted area, 460 J/kgK and emissivity 0.55. For a
50 °C start in a 20 °C room they give half times of 20.6 and 25.5 minutes. The scored numbers use the logged start
and room temperatures and nothing else (`python scripts/home_rotor_cooling.py <start> <room>`).

| File | sha256 |
|---|---|
| registration.json | `e4c92c0ed8f12567ecccdff850736d3d99a329d1af47dd6269d763ac14c0f4d9` |
| registration_run2.json | `e2c13d7da680f6d54f5f934baff9ac365846d0ffe7eb59da24034efdeb17c6c6` |
| fsae_suspension/scripts/home_rotor_cooling.py | `bad4dd7d9edeedb850836b825875634ba1f0688e6e2d0de9a7cb41693b4f1fc2` |
| fsae_suspension/suspension/brake_thermal.py | `e41876516b143a3d92b25106fa2eda7633a909c532a54037a8684d5b8df9134c` |

**Scoring.** t = 0 is the first reading 3 minutes after the rotor is set up. Each prediction on its own passes when its
half time is within 30 % of the logged one. Not scored if the temperature at t = 0 is less than 15 K above the room,
the log ends before the excess has halved, or the rotor was wet at setup. Reported alongside, not scored:
the RMS difference over the log, and both predictions at emissivity 0.3 and 0.8 (half times 16 to 33 minutes for
the 50 °C example, which shows how much the surface matters).

**Mass.** Scored at 6.0 kg as weighed. The measured dimensions give about 7 to 7.8 kg with the hat, so either the
scale reads low or ruler readings of the plates and vanes read high. If the scale is checked before scoring against a
known weight of at least 2 kg and is off by more than 3 %, the mass is corrected by that ratio; reported either way.

**Declared uncertainties**, fixed now: emissivity (shiny plates with mild rust, rusty vanes), the mass, probe contact,
air movement in the room, the hat simplified to a cylinder, and the vane gap taken as the ring thickness less both
plates. No change against this data: any change is registered with its reason and scored on a new run.

Procedure, geometry and the full rule: `registration.json`, with the changes for run 2 in `registration_run2.json`.

## Run 1: before registration, not blind

A first run was made on 2026-12-20 around 02:45 UTC, believing this registration pushed; the push had failed. The
rotor came out of a water bath wet, and the logged half time was about 5 minutes against 21.5 and 26.9 predicted.
An evaporating film of about 11 g of water accounts for the early drop. It is reported with the results as an
unregistered, wet run, not as a blind test, and nothing in the model or this registration changed after it.
