# Registration: a vented disc rotating in still air, predicted before its chart was viewed

Registered 2026-12-20T03:53:00Z. Source: Tirovic, Topouris and Sherwood, Proc IMechE Part D 234(1) 2020 85-97,
doi:10.1177/0954407019838642 (author accepted manuscript, CC BY-NC 4.0).

**Not a blind test of the paper.** Its full text had been read, with the disc geometry (Table 1) and the cross-flow
statements of its Section 5. Figure 7, the only place it gives the standard (solid hub) disc's still-air values, had
not been viewed. This file fixes KinematiK's prediction of that figure before it is looked at.

**Scored:** the solid hub Lotus Elise S2 disc (288 mm, 37 curved vanes, 6.00 kg, wetted area 0.2495 m²), its average
convective coefficient rotating in still air at 275 °C, at each speed Figure 7 plots (437 to 2219 rpm). The fingered
disc is reported, not scored.

**Prediction:** `h_rotating_disc(288, v, wheel_radius_mm=303.5, crossflow_ms=0, t_disc_c=275, t_amb_c=20)`, the spin
speed set to the plotted rpm. Two variants:

| rpm | V1: h over the wetted area (W/m²K) | V2: default area, as h-equivalent (W/m²K) |
|---|---|---|
| 437 | 17.8 | 5.4 |
| 874 | 31.1 | 9.3 |
| 1311 | 42.9 | 12.9 |
| 1748 | 54.1 | 16.2 |
| 2185 | 64.6 | 19.4 |

V1 gives KinematiK the disc's wetted area, as its docstring says to for a vented rotor, so its h compares directly
with the paper's (defined over the same area). V2 is KinematiK with its default area (0.0748 m²), compared as
conductance. At the figure's exact speeds the numbers are recomputed with the same call.

**Pass:** each variant passes when every plotted point is within 30 % of the chart reading; the share within 30 % is
reported either way. Readings to the nearest half of the smallest gridline, each recorded. Not scorable if the chart
cannot be read to 15 %. No change to the model against this figure.

| File | sha256 |
|---|---|
| registration.json | `27b317a88f7cfb2fb27d3bf80d53881e6736dfd85552cd57e94d8b7eef786efd` |
| fsae_suspension/suspension/brake_thermal.py | `e41876516b143a3d92b25106fa2eda7633a909c532a54037a8684d5b8df9134c` |
