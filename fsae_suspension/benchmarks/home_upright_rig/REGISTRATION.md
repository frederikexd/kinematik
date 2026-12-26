# Blind registration: the pull that holds a loaded upright, home rig

Registered 2026-12-26T10:24:00Z, before the run it applies to.

A cardboard upright turns on a pencil taped to a table leg. A pack of 0.600 kg hangs from its outboard end, 180 mm to
the side of the pencil. One level string, tied 98 mm above the pencil, stops the upright from turning, and a luggage
scale in that string shows its pull. In a double wishbone the pencil is the lower ball joint, the string is the upper
wishbone, and the pack is the load.

**Prediction: 1.10 kg**, from KinematiK's link force solver (`suspension/loadpath.py`) on this geometry
(`python scripts/home_upright_rig.py`).

| Verdict | The scale shows |
|---|---|
| Hit | 1.0, 1.1 or 1.2 kg |
| Partial | 0.9 or 1.3 kg |
| Miss | anything else |

If the string only pulled as hard as the pack weighs, the scale would show 0.6 kg: a miss. Three readings are taken and
the median counts.

| File | sha256 |
|---|---|
| registration.json | `cbbd6736743a46413486acc08726240cf3661de7ac2157fecfdd5c65389b0181` |
| fsae_suspension/scripts/home_upright_rig.py | `ca9179afc44a0ba5aa89fe8bb83f387ffc19b6d09d7d667221fa74096d7b3aa6` |
| fsae_suspension/suspension/loadpath.py | `498a579efbf18f8120f72df846683a0c82c3013a41c8092059586c8e08a9b25d` |

**Not scored** if the string is more than 5 degrees from level or touches the table leg, the upright leans more than
3 degrees or touches the leg, the cardboard folds before the number is steady, or the pack on its own does not read
0.6 kg on the same scale. The procedure is in `registration.json`.

**Declared uncertainties**, fixed now: the scale shows steps of 0.1 kg, so a reading is good to about 5 %; 3 mm on
either distance moves the prediction to between 1.05 and 1.16 kg; friction on the pencil.

**What it shows, and what it doesn't.** It checks one link force against a measured one. It is a slow, planar test on
cardboard, and the physics is a lever. It says nothing about the pushrod, the lower wishbone or a real car.

## Trial run, before registration: not blind

With the string at 195 mm instead of 98 mm, the same pack gave 0.6 kg on the scale; the prediction, made before it, was
0.55 kg. It was not registered, whether the string was level was not recorded, and 0.6 kg is also the pack's own
weight, so it is reported here and not scored. The lower string height was chosen after it, to give a prediction far
from the pack's weight.
