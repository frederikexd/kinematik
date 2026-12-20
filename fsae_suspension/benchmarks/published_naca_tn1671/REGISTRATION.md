# Blind prediction: lift-curve slope of three tapered swept wings, NACA TN 1671

Registered 2026-12-20T05:24:00Z, before the report was opened. Source: Latko and Cowan, "Effect of taper ratio on
low-speed static and yawing stability derivatives of 45° sweptback wings with aspect ratio of 2.61", NACA TN 1671,
Langley stability tunnel (public domain).

**What was seen:** the abstract only, which gives every input: aspect ratio 2.61, 45° of sweep at the quarter-chord
line, taper ratios 1.00, 0.50 and 0.25, NACA 0012 normal to the quarter-chord line. No result, table or figure.

**Prediction.** `predict.py`, KinematiK's vortex lattice with the set-up of the ARC CP-916 and NACA TN 1669 tests:
each wing a thin flat plate with straight edges, the stated taper and aspect ratio, and the quarter-chord line swept
45°; free air, 40 x 10 panels, slope from C_L at ±1°. It reproduces both earlier predictions exactly (0.04577 for
TN 1669's untapered 45° wing, 0.06417 for ARC's aspect ratio 4).

| Taper ratio | 1.00 | 0.50 | 0.25 |
|---|---|---|---|
| Predicted dC_L/dα (1/deg) | 0.04577 | 0.04823 | 0.04915 |

**Not fully independent: the taper-1.00 wing.** It is probably the same model as TN 1669's wing 5, whose measured
slope (about 0.0463) has been seen. It is scored and reported, flagged as not independent; the two tapered wings are
the blind part.

**How the measured slope is taken, fixed now.** Each wing in straight flow: the report's own lift-curve slope where it
gives one, as a number or read from its figure; otherwise a least-squares line through its measured C_L between -4° and
+4°. Every wing scored. Hit within 5 %, partial 5 to 10 %, miss over 10 %. Expected direction: a few percent high, as
before. Reported as measured, whichever way it falls.

| File | sha256 |
|---|---|
| predictions.json | `6f16c6c4a15382ec50a9c99e6a8feb2ccad23dc09bef8a05d00b9e9bf691d490` |
| predict.py | `097950b80d02af18abd79ba20ad1add43988341818c35e972d20ae8b5517a295` |
| fsae_suspension/suspension/aero/vortex_lattice.py | `cbfba1bb6ee120a0bb58649b069f96720b3ccd49b4ee7b222f1cc07cfe6bfe6f` |
