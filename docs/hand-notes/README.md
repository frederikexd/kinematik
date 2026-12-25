# Handwritten notes

My notebook pages for KinematiK, scanned as written, mistakes included.

- [Blueprints](blueprints.pdf) (6 pages): 10 to 14 June 2026, with additions on 28 September 2026.
- [Engineering notes](engineering-notes/README.md) (36 pages): started 1 June 2026 as short notes, and added to until
  December 2026 as I learned more. Later pages are not dated one by one.

The later pages use a why/how format. It's how I test myself: do I know why I need this, and how I want to use it?

Some lines are wrong or describe an older version of the code. For example, the underfloor equations on [page 24](engineering-notes/README.md#page-24) are
from my first floor model. It read far too high against wind-tunnel data, so I replaced it
([results](../../fsae_suspension/benchmarks/underfloor_open/RESULTS.md)). The code and [EVIDENCE.md](../EVIDENCE.md)
are the reference, not these notes.

## AI, and how to check this

On the benchmark corners, KinematiK's suspension link forces match Adams View, MATLAB Simscape and Project Chrono to
within 0.001 N ([benchmark](../../BENCHMARK.md)). Its first blind test on a team's car missed: the coolant peak was
11.6 °C too high ([case study](../case-studies/uon-cooling-blind-miss.md)). I publish both because much of the code,
tests included, was written with AI assistance, and you shouldn't have to take my word for it. I wrote and changed
parts of it myself, and I am responsible for all of it.

So don't trust it. Check it:

- **By hand:** [one tie-rod force](../HAND_CHECK_LINK_LOADS.md), with a pencil and no software.
- **Against outside references:** [every benchmark](../../BENCHMARK.md), with what it was compared to and how to
  re-run it.
- **Against measurements:** [the blind tests](../../BLIND_TESTS.md), misses included.
- **Where not to trust it:** [the parts that are weak or untested](../WHERE_TO_TRUST_IT.md).

I also don't check it alone. Formula Student and Formula SAE teams have shared their own parts and data
([case studies](../case-studies/)), and industry engineers and design judges have given detailed feedback on specific
parts ([acknowledgments](../../README.md#acknowledgments)). I changed the work because of it. That is feedback, not an
endorsement, and nobody has reviewed the whole code.

Found something wrong? [Open an issue](https://github.com/frederikexd/kinematik/issues) with the input and the answer
you expected.

"Never LLM" in the blueprints is a different rule: no LLM is integrated into KinematiK. Its answers are calculated, so
they can still be wrong, but they can be traced and checked.

## Why these checks run

AI can write code that looks right and isn't, and so can I. It is my responsibility to make sure it is correct. That is
why GitHub runs the same checks on KinematiK whoever or whatever wrote the change.

| Check | Why: the mistake it guards against | How |
|---|---|---|
| [Tests](../../.github/workflows/tests.yml) | A change breaks something that worked | Runs the test suite on every push to main. The four core solvers must have every line and branch tested |
| [Mutation testing](../../.github/workflows/mutation.yml) | The tests pass, but would pass with wrong code too | Puts small errors in the code, like a flipped sign, and checks that the tests notice. Each listed file must catch at least 99 % |
| [Reproduce](../../.github/workflows/reproduce.yml) | A published number no longer matches the code | Recalculates the published results every week, with fixed library versions |
| [Lint](../../.github/workflows/lint.yml) | Simple slips, like a name that doesn't exist | Checks the code without running it, and allows no findings |
| [CodeQL](../../.github/workflows/codeql.yml) | A security hole in my own code | GitHub's scanner follows how data moves through the code |
| [Security](../../.github/workflows/security.yml) | A known security hole in a library I use, or an unsafe pattern in my code | Checks the libraries against a public list of known problems, and scans the code |

These show that the code does what I meant and keeps doing it. They can't show that the physics is right. That is what
the hand calculations, benchmarks and blind tests are for.
