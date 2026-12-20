# Physics review

A section-by-section re-derivation of [PHYSICS.md](../PHYSICS.md): each equation checked against its published
source, its units, the code that implements it, and an independent number. It finds where the document and the code
disagree, where an equation is used outside its range, and where a model is not the one its evidence covers. It is
done by the author, so it is a self-review; the strongest version of it is a section read by an outside engineer
([OUTSIDE_SCORER.md](OUTSIDE_SCORER.md)).

Two depths. **Reviewed**: every equation re-derived, the code read line by line, numbers recomputed. **Focused pass**:
every constant and name the section quotes checked against the code by script, every equation read against its
standard form and checked for units, and the code read where a doubt arose. A focused pass catches a wrong formula,
a unit error and a document that has drifted from the code; it does not re-run each result.

Findings are recorded here first. Changes to code that alter outputs are made in their own commits, with tests and
the mutation gate, and listed against the finding.

## Status

| Section | Status | Result |
|---|---|---|
| Coordinate System | Focused pass 2026-12-20 | see below |
| 1. Suspension Kinematics | Focused pass 2026-12-20 | see below |
| 2. Vehicle Dynamics | Focused pass 2026-12-20 | see below |
| 3. Tyre Model | Focused pass 2026-12-20 | see below |
| 4. GGV Diagram | Focused pass 2026-12-20 | see below |
| 5. Lap Simulation | Focused pass 2026-12-20 | see below |
| 6. Transient Dynamics | Focused pass 2026-12-20 | see below |
| 7. Differential & Traction Model | Focused pass 2026-12-20 | see below |
| 8. Compliant Kinematics | Focused pass 2026-12-20 | see below |
| 9. Damper Model | Focused pass 2026-12-20 | see below |
| 10. Aero — Panel Method | Focused pass 2026-12-20 | see below |
| 11. Aero — Vortex Lattice Method | Focused pass 2026-12-20 | see below |
| 12. Brake Thermal Model | Reviewed 2026-12-20 | 5 findings, below; the two in code fixed |
| 13. Structural Analysis | Focused pass 2026-12-20 | see below |
| 14. Target Derivation | Focused pass 2026-12-20 | see below |
| 15. Inverse Synthesis | Focused pass 2026-12-20 | see below |
| 16. Steering | Focused pass 2026-12-20 | see below |
| 17. Corner Statics and Structure | Focused pass 2026-12-20 | see below |
| 18. Compliance, Frame and Joints | Focused pass 2026-12-20 | see below |
| 19. Tyre Use, Yaw Moment and Torque Distribution | Focused pass 2026-12-20 | see below |
| 20. Measurement and Uncertainty | Focused pass 2026-12-20 | see below |
| 21. Aerodynamics Beyond the Solvers | Focused pass 2026-12-20 | see below |
| 22. Brakes, Pedal Box and Throttle | Focused pass 2026-12-20 | see below |
| 23. Tyre Thermal, Fitting and Field Tests | Focused pass 2026-12-20 | see below |
| 24. Ride and Damping | Focused pass 2026-12-20 | see below |
| 25. EV and Combustion Powertrain and Energy | Focused pass 2026-12-20 | see below |
| 26. Battery and Cooling Thermal | Focused pass 2026-12-20 | see below |
| 27. Electrical Systems | Focused pass 2026-12-20 | see below |
| 28. Data Acquisition and Sensing | Focused pass 2026-12-20 | see below |
| 29. Structures and Mechanisms Beyond the Corner | Focused pass 2026-12-20 | see below |
| 30. Build Tolerance | Focused pass 2026-12-20 | see below |
| 31. Uncertainty, Tests and Decisions | Focused pass 2026-12-20 | see below |
| 32. Verification of the Physics | Focused pass 2026-12-20 | see below |
| 33. Test Coverage | Focused pass 2026-12-20 | see below |

## 12. Brake thermal model (`brakes.py`)

Reviewed 2026-12-20. The network, heat input and convection surrogate were read in the code and recomputed.

1. **The optimiser's convection read rotors too cool. Closed 2026-12-20.** The rotor design optimiser took its
   convection from `ReferenceRotorCFD`, an analytic surrogate. This review first compared it with
   `brake_thermal.h_rotating_disc` given a cross flow at road speed and found it 1.18 times higher. That was the
   wrong comparison: for a rotor on the car KinematiK's own default is the coefficient measured on an FSAE car
   (Auburn, h = 33.0 + 0.74 v), because the full-speed cross-flow form reads up to 94 % high inside a wheel. Against
   that, the surrogate gave 1.5 to 2.7 times the cooling at 10 to 30 m/s, so the optimiser predicted rotors too
   cool: the unsafe side. **Fix:** a new backend, `OnCarRotorConvection`, wraps the on-car coefficient and is the
   default of `build_convective_map`; the surrogate stays as an explicit option. Tests pin the new values; the brakes
   mutation group is at 99.2 %.
2. **Local, not average, Nusselt number** in the surrogate (0.0296 against 0.037 for a plate average). No longer the
   default; left as documented, since the surrogate is kept only as an explicit, labelled backend.
3. **The spin term was a constant. Closed 2026-12-20.** `1 + spin_augment · (v_tip / v − 1.0 + 1.0)` with
   `v_tip = v` is the constant `1 + spin_augment`; the code now says so and a test pins it.
4. **Braking power includes drag.** `P = m |a| v` uses the lap's total deceleration, so aerodynamic drag and rolling
   resistance are counted as brake heat. That overestimates the heat, the safe side for a rotor check, by roughly the
   drag share of deceleration (more at high speed with downforce). Now stated in PHYSICS.md.
5. **The document described less than the code does.** The code splits heat front and rear by brake bias and halves it
   per rotor, sends 92 % into the disc and 8 % to the pad (a typical partition for an iron disc and organic pad), and
   includes radiation from the ring. PHYSICS.md section 12 now says so.

## Focused pass, sections 1 to 33 (2026-12-20)

**Cross-check.** Every code name and every stated default in PHYSICS.md exists in the code (a script over all
sections, the whole package and its tests). The only unmatched items were mathematical symbols and section numbers.

**Equations checked against their standard forms.** Kinematics and anti-geometry (Milliken, Gillespie); lateral and
longitudinal load transfer, roll stiffness and their derivatives (re-derived); Pacejka MF 5.2 and MF 6.1; the planar
and bicycle vehicle models with relaxation; quasi-steady lap simulation; damping ratio and ride rate; panel and
vortex-lattice relations; bolted joints, welds, bearing and buckling (Shigley, VDI 2230, ISO 76); brush-theory
pneumatic trail and Ackermann; strain-gauge bridges and calibration; Sutherland viscosity; brake torque, balance bar
and stop energy; compressible orifice flow and choked restrictor flow (recomputed: 0.0745 kg/s at 20 mm, 101.325 kPa,
298 K); the tyre thermal network; ISO 8608 road classes; EV and combustion road load, the upshift speed (re-derived),
MF 6.1 rolling resistance (shown identical to Pacejka's); Haaland, Darcy–Weisbach and cross-flow ε-NTU; the
IEC 60364-5-54 adiabatic wire constant and the fuse crossover (re-derived), IPC-2221, Onderdonk, Hammerstad–Jensen;
CAN frame length, bit stuffing and response time (Davis et al.); the IMU lever arm and α_max = μg/L (re-derived);
Guyan reduction; sample size and coast-down.

**Findings.**

1. **§6 Transient: the document left out the steer angle.** The front slip angle is arctan((v + a r)/u) − δ; the code
   subtracts the steer, the document did not show it. Document corrected.
2. **§13 Structures: a units gap in the document.** The plate deflection 5 p a⁴/(384 E I) needs I per unit width (or a
   load per length); the code (`tubeframe.py`) uses I = t³/12 per unit width, the document did not say so. Corrected.
3. **§3 Tyre: the simple MF path drops two scale factors.** It omits LFZO in dfz and Ky and LMUY in SVy, which is
   exact when they are 1 (the default); the full `.tir` path applies them. Now stated.
4. **§31 Tilt-test CG: the formula gives the height above the axles.** h = r + ΔW L/(W tan θ). The planner
   (`earshot.resolve_tilt_cg`) uses the full CG height for the expected weight shift. Recomputed for a 300 mm CG, a
   230 mm loaded radius and a 20° tilt: its scale term is exactly right and its angle term about four times too
   large, so the delivered band reads 4.8 % against a correct 4.1 %: pessimistic, the safe side. It also leaves out
   the loaded radius's own uncertainty. Document corrected; code open.
5. **§33 Test coverage: stale.** It said the underfloor channel had no dedicated test; it now has three test files.
   Corrected.

No equation was found wrong in the code apart from §12 (above, fixed) and §31 (pessimistic, fixed). Sections 30, 32 and 33 hold no
equations to re-derive: their code and test references were checked by the cross-check, their reported results not
re-run here.
