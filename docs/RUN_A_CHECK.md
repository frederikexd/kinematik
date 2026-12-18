# Run a check with KinematiK

Formula Student teams can send their files and get a check back, free. Most checks also run in the
[app](https://kinematik-ijzpvutb92x7n3yzo7sdqc.streamlit.app/) if you would rather run them yourself. This page says
what to send for each check, what comes back, and how your files are handled.

**To ask for a check:** message Frederik Thio on LinkedIn, and share the files by a link (Google Drive or similar)
or by email. Results usually come back within a few days of the files arriving.

## How your files are handled

- Used only for the check you asked for, and deleted when it is done.
- Not committed to this repository and not shown to any other team.
- Nothing about your team is published without your written approval of the exact text: no case study, post or
  acknowledgment until you have read it and said yes.
- A blind prediction registered before your test publishes only checksums of your files, not the files themselves
  ([example](../fsae_suspension/benchmarks/team_gauged_links/REGISTRATION.md)).

## Harness against the ECU, before first power-up

**Send:**
- The ECU setup:
  - Performance Electronics PE3: the tune (`.ped`), with every output named under Setup Digital Names (Engine tab).
    The output names are how the check reads which function is on which pin.
  - MoTeC M1: the package's Wiring Summary (M1 Tune: Help » Package Wiring), saved or copied as text, CSV, Excel,
    HTML or PDF.
- The harness wiring tables: a spreadsheet or CSV, a harness tool's export (such as harness.design), or a table with
  one row per ECU pin.
- Optional: the harness drawing PDF with its parts list, so wire gauge can be checked against each contact's rated
  range.

**You get back:** every ECU pin with its result; any function on a different pin in the setup and the harness; any
wired pin the setup does not use; any connector pin or bulkhead position two circuits claim; relay coils fed through
another relay's output; gauge outside a contact's range; differential pairs not marked twisted; and a short list of
what to confirm on the bench.

**What it cannot do:** confirm that a relay is physically wired to the right output. Test each output from the ECU's
own diagnostics with the car on the bench. Example: [Calvin Racing](case-studies/calvin-harness-ecu.md).

## Link and pickup loads

**Send:**
- The corner's hardpoints in one coordinate frame, and where zero is: wishbone inner and outer points, tie rod inner
  and outer, pushrod or pullrod ends, rocker pivot axis and rocker points, damper mounts, wheel centre.
- Vehicle numbers: mass with driver, weight split, CG height, wheelbase, track, tyre radius.
- The load cases you design to, such as braking, cornering and bump in g.

**You get back:** the force in each link and at each pickup, tension or compression, per load case; motion ratio over
travel; rocker and mount loads, including any bending couple at the mount. Examples:
[BCU Racing's rocker mount](case-studies/bcu-rocker-mount.md).

**What it cannot do:** the loads assume rigid links and quasi-static load cases; they are a check on your own design
loads, not a replacement for them. Check them against your hand calculations, your simulation and, where you have
it, test data. The tie-rod force can be checked with a pencil: [Check a tie-rod force by hand](HAND_CHECK_LINK_LOADS.md).

## A blind prediction before your test

If your team is going to measure something on the car (link loads with strain gauges, camber or bump steer over
travel, motion ratio with a tape and a jack), KinematiK can predict it from your design first. The prediction and the
pass limits are pushed to this repository, with checksums, before you measure; after your test, the comparison is
published with your approval, misses included. That gives you an independent check on your design numbers, and it
tests KinematiK against a real car.

**Send:** the same inputs as the check above, plus what you plan to measure and how. Example:
[a registration made before a team's strain-gauge testing](../fsae_suspension/benchmarks/team_gauged_links/REGISTRATION.md).

## Circuit boards before first power-up

**Send:** the board file (KiCad `.kicad_pcb`, or Altium).

**You get back:** the different-net pad pairs closest together, supply-to-ground pairs first, grouped into the places
to inspect first after reflow.

**What it cannot do:** see whether a bridge actually formed, a part is missing or a signal is wrong. It points the
inspection; it does not replace it.
