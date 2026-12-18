# Motor and inverter thermal mass in the coolant model: what to enter

`cooling_transient.TransientLoop` can give the parts that make the heat (motor and inverter) a thermal mass of their
own, joined to the coolant by a conductance. Their loss heats them first and reaches the coolant with a lag. Leave
both fields out and every loss goes straight into the coolant, as before.

| Field | Meaning | Unit |
|---|---|---|
| `parts_thermal_mass_j_k` | heat capacity of the motor and inverter parts that warm up with the loss | J/K |
| `parts_to_coolant_w_per_k` | how easily that heat reaches the coolant | W/K |

Both come from the parts, never from a logged coolant temperature. Fitting them until a logged run matches is
calibration on that run, and the run can then no longer test them.

## Thermal mass

Add up the parts' masses by material and multiply by each material's specific heat (`METAL_CP_J_KGK`): copper
385, steel 490, aluminium 900 J/kg·K. Count what heats up with the loss: windings, laminations, housing, and the
inverter's heatsink and baseplate. Leave out the coolant itself, which is already in `thermal_mass_j_k`.

## Conductance

In order of preference:

1. **The datasheet.** Some motor and inverter datasheets give a thermal resistance from winding (or junction) to
   coolant, in K/W. The conductance is its inverse: G = 1 / R.
2. **The geometry.** Through a layer, G = k × A / t: the layer's conductivity k (W/m·K), the area the heat crosses
   to the cooling jacket A (m²), and the layer's thickness t (m). For a potted winding, k is the potting compound's,
   from its datasheet. Filled compounds conduct several times better than plain epoxy, so the datasheet matters.
   For layers in series, add their resistances (t / k A) and invert the sum.
3. **A bench test.** Heat the motor with a known DC current through the windings while the pump runs, log the
   winding and coolant temperatures, and read G = loss / (winding − coolant) once both are steady.

## Check the numbers before a run

The parts' time constant is τ = thermal mass / conductance. Compare it with the length of a run:

- τ much shorter than a run: the parts follow the coolant closely, and the result is close to the one-mass loop.
- τ about as long as a run or longer: much of the run's heat stays in the parts, and the coolant peaks lower.

**A worked example, with made-up values.** A 12 kg motor of 5 kg copper, 4 kg steel and 3 kg aluminium holds
5 × 385 + 4 × 490 + 3 × 900 ≈ 6,600 J/K. If its heat crosses 0.05 m² of potting 5 mm thick, a compound of 0.8 W/m·K
gives G = 0.8 × 0.05 / 0.005 = 8 W/K, and τ ≈ 6,600 / 8 ≈ 830 s, about 14 minutes, so about as long as an
endurance stint. A plain epoxy of 0.2 W/m·K gives 2 W/K and τ ≈ 55 minutes. These numbers only show the method.
Use your own parts.

`tests/test_cooling_transient.py` checks that the model follows τ = mass / conductance, and that it matches a general
ODE solver step by step and over a whole run.
