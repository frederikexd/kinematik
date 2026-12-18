# Template: the next blind coolant registration

For the next logged run a team shares with the coolant temperatures held back. Fill it in from the team's data and
push it in its own commit before any logged temperature is received. Nothing here holds team data.

The first registration ([REGISTRATION.md](REGISTRATION.md)) missed; the
[case study](../../../docs/case-studies/uon-cooling-blind-miss.md) found that less heat reached the coolant than
assumed and the radiator rejected more than its geometry rating. Since then the model can hold heat in the motor and
inverter ([guide](../../../docs/COOLANT_PARTS_MASS.md)). This registration measures whether that helps.

## Scope (registration_scope: confirm with the team before the lock)

- **What:** coolant temperature at the sensor the team names, °C as logged.
- **Where:** the loop and sensor position, in the team's words.
- **Convention:** time in s from the start of the run; temperatures in °C.
- **Condition:** which runs, each starting from the temperature the team gives, and the ambient.
- **Team confirmed:** date and the team's own words.

## Inputs, fixed before the data

| Input | Source | Never from |
|---|---|---|
| Power and speed trace | the team's log | |
| Loss into the loop | the team's motor and inverter efficiencies | the logged temperatures |
| Coolant and wetted-metal thermal mass | coolant volume and metal masses (`thermal_mass_j_k`) | a model tuned to the logs |
| Parts thermal mass | motor and inverter masses by material | the logged temperatures |
| Parts conductance | datasheet thermal resistance, or geometry, or a bench test, as the guide says | the logged temperatures |
| Radiator | core geometry, `ua_scale` = 1 | the first run's 1.4 |
| Air speed at the core | vehicle speed × a ratio the team supports with its own data | |

## Two predictions, both registered

1. **Without the parts' mass:** the same model as the first registration.
2. **With the parts' mass:** the model as it now stands.

Both are scored. The fix helped only if the second scores better on this run.

## Scoring (unchanged from the first registration)

For each run: peak within 3 K a hit, within 6 K a partial; RMS over the run within 3 K a hit, within 5 K a partial.
Every run and metric is reported, misses included. Any change after the data is registered with its reason and scored
on another run.

## Checksums to publish

registration.json, predictions.json, inputs.json (team data), the power and speed trace (team data), and the solver
files (`cooling_transient.py`, `radiator_geometry.py`, `cooling.py`), as in the first registration.
