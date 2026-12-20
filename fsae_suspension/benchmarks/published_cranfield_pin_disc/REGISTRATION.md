# Blind registration: the vented-disc model on a disc it has never seen (Cranfield pin-vented disc)

Registered 2026-12-20T04:30:00Z, before the paper was opened. Source: Mingozzi, Verdin, Gucci and Tirovic, "CFD and
experimental study of heat dissipation from an anti-coning, pin vented, inboard mounted brake disc", Proc IMechE Part
D (2023) 3133-3145, CC BY 4.0.

**What was seen:** the abstract only. No figure, table or number from the paper.

**Why.** The vented-disc model's two constants were fitted on one Lotus Elise disc (Cranfield Figures 7 and 9), so
it reproduces those points and that proves nothing. This is its first test on another disc, from another paper,
measured on the same lab's spin rig.

**Scored:** every measured average convective coefficient the paper reports as a number or in a chart readable to
15 %, at its stated conditions. CFD values are not scored. Two models, each on its own:

- **vented v2**: `vented_disc.h_vented(disc, rpm, crossflow_ms=U, t_disc_c=T, t_amb_c=Ta)`, unchanged;
- **KinematiK today**: `brake_thermal.h_rotating_disc` at the disc's rotational speed, over the wetted area.

**Inputs, fixed now.** Dimensions, areas and rig conditions from the paper wherever it states them. Pins are treated as
vanes: the vane count is the number of pins per row (the number of radial channels), the vane width is the pin
diameter, and the gap is the overall thickness less both plates. Anything the paper does not state takes a default
fixed here (gap 40 % of the overall thickness, plates 30 % each, pin width 6 mm, ambient 20 °C, areas from
`rotor_area`), and is recorded. No input is chosen after the measured values are seen.

**Pass:** a model passes when at least 80 % of the scored points are within 30 %; every point and the share within
30 % are reported. Not scorable if the paper has no measured coefficient readable to 15 %, or not the rotational speed
and outer diameter.

**Declared limits.** The disc is pin-vented and the model was built for vanes: a miss may say the model does not carry
over to pins rather than that it is wrong for vanes. Anti-coning discs draw air from the other side and cool worse;
the model has no term for that. No change to either model against this paper.

| File | sha256 |
|---|---|
| registration.json | `0ce0d1748522236955b0d8dd1684717553bc29f3fb5d7a7ea204b6c76cd441bf` |
| fsae_suspension/suspension/vented_disc.py | `434e64b1ef0a0dc23a8c35bcb0a7239aaa0f98e431600ed76b3325732054506f` |
| fsae_suspension/suspension/rotor_area.py | `5487e0fd96a9e6d49537ccc4ff998db33edffe78c0c1fcc82ce9d895fd7033a5` |
| fsae_suspension/suspension/brake_thermal.py | `e41876516b143a3d92b25106fa2eda7633a909c532a54037a8684d5b8df9134c` |
