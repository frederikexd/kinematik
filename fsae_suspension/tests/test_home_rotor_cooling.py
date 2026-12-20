# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The home rotor cooling test (benchmarks/home_rotor_cooling): the registered predictions stay as registered, and
the scoring rule does what REGISTRATION.md says."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import home_rotor_cooling as hrc  # noqa: E402

REG = json.loads((hrc.BENCH / "registration.json").read_text())


def test_registered_example_is_reproduced():
    for variant, registered in REG["example_50c_start_20c_room"].items():
        r = hrc.predict(50.0, 20.0, variant)
        assert r["half_time_min"] == pytest.approx(registered["half_time_min"], abs=0.05)
        for minute in ("30", "60", "90"):
            assert r["temperature_c_each_minute"][int(minute)] == pytest.approx(registered["at_min"][minute], abs=0.05)


def test_areas_follow_the_measured_geometry():
    a = hrc.areas_m2()
    assert a["wetted"] == pytest.approx(REG["areas_m2"]["wetted"], abs=5e-4)
    assert a["outer"] == pytest.approx(REG["areas_m2"]["outer"], abs=5e-4)
    assert a["outer"] < a["wetted"]
    assert sum(a["parts"].values()) == pytest.approx(a["wetted"], abs=1e-4)


def test_radiating_from_the_outer_surfaces_only_cools_slower():
    as_is = hrc.predict(50.0, 20.0, "as_is")["half_time_min"]
    env = hrc.predict(50.0, 20.0, "envelope")["half_time_min"]
    assert env > as_is
    # more emissive or lighter rotors cool faster
    assert hrc.predict(50.0, 20.0, emissivity=0.8)["half_time_min"] < as_is
    assert hrc.predict(50.0, 20.0, mass_kg=5.0)["half_time_min"] < as_is


def test_cooling_is_monotonic_and_approaches_the_room():
    c = hrc.predict(50.0, 20.0, minutes=240)["temperature_c_each_minute"]
    assert c[0] == 50.0
    assert all(b <= a for a, b in zip(c, c[1:]))         # stored to 0.01 °C, so the tail can repeat
    assert all(b < a for a, b in zip(c[:120], c[1:120]))
    assert 20.0 < c[-1] < 21.0


def test_bad_inputs_are_refused():
    with pytest.raises(ValueError):
        hrc.predict(20.0, 20.0)
    with pytest.raises(ValueError):
        hrc.predict(50.0, 20.0, "flat")
    with pytest.raises(ValueError):
        hrc.score([0.0], [50.0], 20.0)


def _log_from(variant: str, stretch: float, t0: float = 50.0, ta: float = 20.0):
    """A log that cools like `variant` with time stretched by `stretch`, read every minute for 120 min."""
    c = hrc.predict(t0, ta, variant, minutes=240)["temperature_c_each_minute"]
    times = [float(m) for m in range(121)]
    temps = []
    for tm in times:
        x = tm / stretch
        i = int(x)
        temps.append(c[i] + (c[i + 1] - c[i]) * (x - i))
    return times, temps


def test_score_passes_a_log_that_matches_and_misses_one_that_does_not():
    times, temps = _log_from("as_is", 1.0)
    s = hrc.score(times, temps, 20.0)
    assert s["scorable"] and s["runs"]["as_is"]["passed"]
    assert abs(s["runs"]["as_is"]["rel"]) < 0.02 and s["runs"]["as_is"]["rms_k"] < 0.2
    times, temps = _log_from("as_is", 1.6)            # cools 1.6 times slower than predicted
    s = hrc.score(times, temps, 20.0)
    assert not s["runs"]["as_is"]["passed"]
    assert s["runs"]["as_is"]["rel"] == pytest.approx(1 / 1.6 - 1, abs=0.02)


def test_runs_that_cannot_be_scored_say_why():
    assert not hrc.score([0.0, 1.0], [30.0, 29.0], 20.0)["scorable"]          # only 10 K above the room
    s = hrc.score([0.0, 5.0, 10.0], [50.0, 45.0, 41.0], 20.0)                  # stopped before halving
    assert not s["scorable"] and "halved" in s["reason"]


def test_logged_half_time_interpolates():
    assert hrc.logged_half_time([0.0, 10.0, 20.0], [50.0, 40.0, 30.0], 20.0) == pytest.approx(15.0)
    assert hrc.logged_half_time([0.0, 10.0], [50.0, 45.0], 20.0) is None


def test_log_file_round_trip(tmp_path):
    times, temps = _log_from("envelope", 1.0)
    f = tmp_path / "log.csv"
    f.write_text("# room_c,20\ntime_min,temp_c\n" + "".join(f"{t},{c}\n" for t, c in zip(times, temps)))
    t2, c2, ta = hrc._read_log(f)
    assert ta == 20.0 and t2 == times and c2 == pytest.approx(temps)
    assert hrc.main(["--score", str(f)]) == 0
    assert hrc.main(["50", "20"]) == 0
