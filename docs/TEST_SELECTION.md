# How the next blind tests are chosen

The fairest criticism of KinematiK's blind tests is that the registrant picked the papers, often the ones most likely
to hit. A test that is blind to the data can still be steered by the choice of data. So the choice is now registered
too: the list of reports is committed before any of them is screened, and the list is worked through in order.

## Rules

1. **A queue is committed first.** It lists the reports, says how the list was made, and says what was seen while
   making it. Queues live in `fsae_suspension/benchmarks/selection_queues/`.
2. **In order, no skipping.** Each report is taken in turn. None is dropped, reordered or replaced once the queue is
   committed.
3. **Every report gets an outcome.** It is screened first, against two questions only: are the model's inputs given,
   and are the results measured rather than calculated? If the screen passes, the report is registered as a blind test
   before its results are read. If it fails, the queue records "screened out" and why, in a commit, and no prediction
   is made.
4. **The model is whatever is on main when the test is registered.** Every model change made between tests in a queue
   is listed in the queue file, so a later hit cannot be credited to a change made after an earlier miss without that
   showing.
5. **A queue is reported as a whole.** Its tally (hits, partials, misses, screened out) is published when the last item
   is done. Abandoning a queue is allowed only by a commit that says so and why, and the abandoned items stay listed.

## Queues

| Queue | Committed | Items | Status |
|---|---|---|---|
| [Wings near the ground, measured](../fsae_suspension/benchmarks/selection_queues/ground_effect_2026-12.json) | 2026-12-20 | 7 NACA and NASA reports | none screened yet |

The first queue covers ground effect, the aerodynamics closest to a Formula SAE car that KinematiK's vortex lattice
models. It was made by one web search, and every report that search returned is listed. The eligibility rule meant to
come before the search was not written down first. Taking every result instead leaves nothing to choose.
