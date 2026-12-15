"""A team's blind-test result is published only with that team's written consent: every RESULTS.md under a
benchmarks/team_* folder must say so, with the date. The registration (checksums only) needs no consent; the result,
which carries the team's logged numbers, does."""
import re
from pathlib import Path

BENCH = Path(__file__).resolve().parent.parent / "benchmarks"
LINE = re.compile(r"^Published with the team's written consent, \d{4}-\d{2}-\d{2}\.", re.M)


def test_every_team_result_records_the_teams_consent():
    missing = [str(p.relative_to(BENCH)) for p in sorted(BENCH.glob("team_*/RESULTS.md"))
               if not LINE.search(p.read_text(encoding="utf-8"))]
    assert not missing, (
        "These team results carry no consent line. Add \"Published with the team's written consent, YYYY-MM-DD.\" "
        f"only once the team has approved the exact text: {missing}")


def test_the_consent_line_is_recognised():
    assert LINE.search("# Result\n\nPublished with the team's written consent, 2026-12-20.\n")
    assert not LINE.search("Published with consent.")
