# Module map

Some KinematiK tools have names that don't say what they do. This table gives the plain version and the file
behind each one (all under `fsae_suspension/suspension/`). [FEATURES.md](../FEATURES.md) has the detail.

| Name in the app | File | What it does |
|---|---|---|
| Proof Engine | `proof_engine.py` | Grades the evidence behind each input (measured, derived or estimated) and shows which uncertain inputs move the results most |
| Saboteur | `saboteur.py` | Corrupts inputs on purpose (unit slips, sign errors) in a copy of the data, to show which mistakes the results would reveal and which would go unnoticed |
| Phantom Car | `phantom_car.py` | Adds up the safety margins different subsystems apply to the same shared numbers, to show where margins stack |
| Earshot | `earshot.py` | Checks before a test day whether the planned laps can detect the expected difference above the driver's lap-to-lap scatter |
| Fusebox | `fusebox.py` | For an overload path, estimates which part is most likely to fail first, so a cheap part can be made to fail before an expensive one |
| Ghost Topology | `ghost_topology.py` | Solves the suspension with part deflection under transient loads, to show how far the geometry moves from the design |
| Stochastic Inversion | `kinematik_stochastic.py` | Applies fabrication tolerances to the hardpoints and estimates how many built cars stay within the kinematic targets |
| InverseGenesis | `inverse_genesis.py`, `genesis_*.py` | Proposes hardpoints from target camber, roll centre and bump steer curves, inside packaging limits |
| InverseGenesis-FullCar | `inverse_genesis_fullcar.py` | The same, for the whole car at once |
| Architecture Synthesis | `arch_synth.py` | Searches suspension layout choices and geometry together |
| MorphMesh | `morphmesh.py` | Grows a bracket shape against the changing load directions from Ghost Topology, limited by what the shop can make |
| Phantom Envelope | `phantom_envelope.py` | The space a moving corner sweeps through over its travel, for packaging clearance checks |
| FlexGen | `flexgen.py` | Designs a flexure blade to replace a ball joint, with its equivalent spring rate |
| SimulForge | `simulforge.py` | Solves mechanical and electrical models of the car together, for example an actuator and its supply |
| OmniCore | `omnicore.py` | Compares the results of InverseGenesis, SimulForge and MorphMesh and shows where they disagree |
| Myth-Buster | `mythbuster.py`, `myth_*.py` | Rule-based checker for cross-subsystem assumptions ("does X affect Y?") |
| Express Lane | `express.py`, `express_jobs.py` | Runs a check from a short request plus the data files a team sends |
| BQ796xx | `bq796xx.py` | Models Texas Instruments BQ796xx battery-monitor chips for BMS checks |
