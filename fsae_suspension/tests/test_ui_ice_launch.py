"""The combustion launch panel: the FSAE staging option and the evidence caption render, and staging shortens the time."""
from pathlib import Path

from streamlit.testing.v1 import AppTest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = f"""
import sys
sys.path.insert(0, {str(ROOT)!r})
from ui import ice_powertrain
ice_powertrain.render()
"""


def _time_s(at) -> float:
    m = next(x for x in at.metric if x.label == "75 m")
    return float(m.value.split()[0])


def test_staging_option_and_evidence_caption():
    at = AppTest.from_string(SCRIPT, default_timeout=300).run()
    assert not at.exception
    assert any("blind tests" in c.value and "WHERE_TO_TRUST_IT" in c.value for c in at.caption)
    rest = _time_s(at)
    next(c for c in at.checkbox if c.key == "ice_staged").check().run()
    assert not at.exception
    assert _time_s(at) < rest
