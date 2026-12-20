# Blind prediction: lift-curve slope of untapered wings, NACA TN 1669

Registered 2026-12-20T05:16:00Z, before the report's results were read. Source: Goodman and Brewer, "Investigation at
low speeds of the effect of aspect ratio and sweep on static and yawing stability derivatives of untapered wings",
NACA TN 1669, Langley stability tunnel (public domain).

**What was seen.** By the registrant: the abstract only. By the repository owner, before registering: that the model
section gives each wing's aspect ratio and sweep and that a lift-curve slope is reported. No result, table or figure
of results was read.

**Prediction.** `predict.py` (KinematiK's vortex lattice, the set-up of the ARC CP-916 test): each wing a thin flat
untapered plate of the stated aspect ratio and sweep, constant streamwise chord, streamwise tips, free air, 40 x 10
panels, slope from C_L at ±1°. Lift-curve slope per degree for the planforms expected:

| Aspect ratio | Sweep 0° | Sweep 45° | Sweep 60° |
|---|---|---|---|
| 1.34 | 0.0331 | 0.03174 | 0.02896 |
| 2.61 | 0.05186 | 0.04577 | 0.03754 |
| 5.16 | 0.07100 | 0.05720 | 0.04403 |

Any wing the report lists at another aspect ratio or sweep is computed with `slope_per_deg(aspect_ratio, sweep_deg)`
in `predict.py`, unchanged. The script reproduces the ARC CP-916 prediction at aspect ratio 4 (0.06417 per degree).

**How the measured slope is taken, fixed now.** Each wing in straight (unyawed) flow: the report's own lift-curve slope
where it gives one, as a number or read from its figure; otherwise a least-squares line through its measured C_L
between -4° and +4°. Every wing tested is scored, none left out.

| Difference from measured | Verdict |
|---|---|
| ≤ 5 % | hit |
| 5 to 10 % | partial |
| > 10 % | miss |

**Expected direction, stated beforehand.** The solver is inviscid and models neither thickness nor the boundary
layer, so over-prediction by a few percent is the expected bias, as in the ARC test; it missed there only at aspect
ratio 0.5. Tips are taken streamwise; if the report's tips are cut differently, that is a declared simplification,
not changed after. The result is reported as measured, whichever way it falls.

| File | sha256 |
|---|---|
| predictions.json | `cba4be0d841b90445560d04c1dae8bccd6776bfedd3c7c0a20988bcba59b547b` |
| predict.py | `03f71f7aa89925e20cb4fd8055c72330e3bc60e134cb316066a7a562780680df` |
| fsae_suspension/suspension/aero/vortex_lattice.py | `cbfba1bb6ee120a0bb58649b069f96720b3ccd49b4ee7b222f1cc07cfe6bfe6f` |
