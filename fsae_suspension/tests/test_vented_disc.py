# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Convection from a spinning vented disc (suspension/vented_disc.py): the hand formulas, and the development fit
on Cranfield's Figure 7 stays as recorded."""
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import vented_disc as vd  # noqa: E402
from suspension.brake_thermal import h_still_air_disc  # noqa: E402

LOTUS = vd.VentedDisc(288.0, 182.0, 10.0, 37, 6.0, 0.1321, 0.1174)
FIT = json.loads((ROOT / "benchmarks" / "vented_disc" / "fit.json").read_text())


def test_air_properties_follow_the_table():
    assert vd.air_properties(300.0) == pytest.approx((0.0263, 15.89e-6, 0.707))
    assert vd.air_properties(425.0) == pytest.approx((0.03555, 29.40e-6, 0.688))
    assert vd.air_properties(600.0) == pytest.approx((0.0469, 52.69e-6, 0.685))
    assert vd.air_properties(200.0) == vd.air_properties(300.0)
    assert vd.air_properties(900.0) == vd.air_properties(600.0)


def test_channel_geometry_by_hand():
    dh, length, r_m = vd.channel_geometry(LOTUS)
    w = 2 * math.pi * 0.1175 / 37 - 0.006
    assert r_m == pytest.approx(0.1175)
    assert length == pytest.approx(0.053)
    assert dh == pytest.approx(2 * w * 0.010 / (w + 0.010))
    longer = vd.VentedDisc(288.0, 182.0, 10.0, 37, 6.0, 0.1321, 0.1174, vane_length_mm=60.0)
    assert vd.channel_geometry(longer)[1] == pytest.approx(0.060)
    assert LOTUS.wetted_area_m2 == pytest.approx(0.2495)


def test_outer_coefficient_by_hand():
    k, nu, pr = vd.air_properties(0.5 * (275 + 20) + 273.15)
    omega = 1331 * 2 * math.pi / 60
    re = omega * 0.144 ** 2 / nu
    h_spin = max(0.36 * re ** 0.5, 0.015 * re ** 0.8) * k / 0.144
    assert vd.h_outer(LOTUS, 1331, t_disc_c=275, t_amb_c=20) == pytest.approx(h_spin)
    u = 13.9
    rex = u * 0.288 / nu
    h_x = 0.664 * rex ** 0.5 * pr ** (1 / 3) * k / 0.288
    assert vd.h_outer(LOTUS, 1331, crossflow_ms=u, t_disc_c=275, t_amb_c=20) == pytest.approx(math.hypot(h_spin, h_x))
    assert vd.h_outer(LOTUS, -1331, t_disc_c=275, t_amb_c=20) == pytest.approx(h_spin)


def test_turbulent_forms_take_over_at_high_reynolds():
    big = vd.VentedDisc(400.0, 250.0, 12.0, 40, 6.0, 0.25, 0.2)
    k, nu, pr = vd.air_properties(0.5 * (100 + 25) + 273.15)
    omega = 3000 * 2 * math.pi / 60
    re = omega * 0.2 ** 2 / nu
    assert re > 2.4e5
    h_spin = 0.015 * re ** 0.8 * k / 0.2
    assert vd.h_outer(big, 3000) == pytest.approx(h_spin)
    rex = 40.0 * 0.4 / nu
    assert rex > 5e5
    h_x = (0.037 * rex ** 0.8 - 871.0) * pr ** (1 / 3) * k / 0.4
    assert vd.h_outer(big, 3000, crossflow_ms=-40.0) == pytest.approx(math.hypot(h_spin, h_x))


def test_still_air_is_the_floor():
    assert vd.h_outer(LOTUS, 0.0, t_disc_c=275, t_amb_c=20) == pytest.approx(h_still_air_disc(288.0, 275, 20))
    assert vd.h_channels(LOTUS, 0.0) == 0.0


def test_channel_coefficient_by_hand():
    k, nu, pr = vd.air_properties(0.5 * (275 + 20) + 273.15)
    dh = vd.channel_geometry(LOTUS)[0]
    tip = 1331 * 2 * math.pi / 60 * 0.144
    h = vd.CHANNEL_COEFF * (tip * dh / nu) ** 0.8 * pr ** 0.4 * k / dh   # no cross flow: the tip speed alone
    assert vd.h_channels(LOTUS, 1331, t_disc_c=275, t_amb_c=20) == pytest.approx(h)
    assert vd.h_channels(LOTUS, 1331, t_disc_c=275, t_amb_c=20, channel_coeff=0.023) == pytest.approx(
        h * 0.023 / vd.CHANNEL_COEFF)
    assert vd.h_channels(LOTUS, -1331, t_disc_c=275, t_amb_c=20) == pytest.approx(h)


def test_equivalent_coefficient_weights_by_area():
    ho = vd.h_outer(LOTUS, 881, crossflow_ms=5.0, t_disc_c=275, t_amb_c=20)
    hc = vd.h_channels(LOTUS, 881, crossflow_ms=5.0, t_disc_c=275, t_amb_c=20)
    assert vd.h_vented(LOTUS, 881, crossflow_ms=5.0, t_disc_c=275, t_amb_c=20) == pytest.approx(
        (ho * 0.1321 + hc * 0.1174) / 0.2495)
    assert vd.h_vented(LOTUS, 881, t_disc_c=275, t_amb_c=20, channel_coeff=0.0) == pytest.approx(
        vd.h_outer(LOTUS, 881, t_disc_c=275, t_amb_c=20) * 0.1321 / 0.2495)


def test_development_fit_is_as_recorded():
    assert vd.CHANNEL_COEFF == pytest.approx(FIT["channel_coeff"])
    assert vd.CROSSFLOW_GAIN == pytest.approx(FIT["crossflow_gain"])
    assert {p["figure"] for p in FIT["fit"]} == {7, 9}
    for p in FIT["fit"]:
        got = vd.h_vented(LOTUS, p["rpm"], crossflow_ms=p["crossflow_ms"], t_disc_c=275, t_amb_c=20)
        assert got == pytest.approx(p["model"], abs=0.05)
        assert abs(p["model"] / p["measured"] - 1) < 0.12
    assert FIT["status"].startswith("development only")


def test_cross_flow_drives_the_channels():
    k, nu, pr = vd.air_properties(0.5 * (275 + 20) + 273.15)
    dh, _, _ = vd.channel_geometry(LOTUS)
    tip = 881 * 2 * math.pi / 60 * 0.144
    speed = math.hypot(tip, vd.CROSSFLOW_GAIN * 10.0)
    want = vd.CHANNEL_COEFF * (speed * dh / nu) ** 0.8 * pr ** 0.4 * k / dh
    assert vd.h_channels(LOTUS, 881, crossflow_ms=10.0, t_disc_c=275, t_amb_c=20) == pytest.approx(want)
    assert vd.h_channels(LOTUS, 881, crossflow_ms=-10.0, t_disc_c=275, t_amb_c=20) == pytest.approx(want)
    assert vd.h_channels(LOTUS, 881, crossflow_ms=10.0, t_disc_c=275, t_amb_c=20, crossflow_gain=0.0) == \
        pytest.approx(vd.h_channels(LOTUS, 881, t_disc_c=275, t_amb_c=20))
    two = vd.h_channels(LOTUS, 881, crossflow_ms=10.0, t_disc_c=275, t_amb_c=20, crossflow_gain=2.0)
    assert two == pytest.approx(vd.CHANNEL_COEFF * (math.hypot(tip, 20.0) * dh / nu) ** 0.8 * pr ** 0.4 * k / dh)
    assert vd.h_vented(LOTUS, 881, crossflow_ms=10.0, t_disc_c=275, t_amb_c=20, crossflow_gain=2.0) == pytest.approx(
        (vd.h_outer(LOTUS, 881, crossflow_ms=10.0, t_disc_c=275, t_amb_c=20) * 0.1321 + two * 0.1174) / 0.2495)
    with pytest.raises(ValueError, match="^the channel coefficient and the cross-flow gain cannot be negative$"):
        vd.h_channels(LOTUS, 881, crossflow_gain=-0.1)


@pytest.mark.parametrize("bad", [
    vd.VentedDisc(288.0, 300.0, 10.0, 37, 6.0, 0.13, 0.11), vd.VentedDisc(288.0, 0.0, 10.0, 37, 6.0, 0.13, 0.11),
    vd.VentedDisc(288.0, 182.0, 0.0, 37, 6.0, 0.13, 0.11), vd.VentedDisc(288.0, 182.0, 10.0, 0, 6.0, 0.13, 0.11),
    vd.VentedDisc(288.0, 182.0, 10.0, 37, -1.0, 0.13, 0.11), vd.VentedDisc(288.0, 182.0, 10.0, 37, 6.0, 0.0, 0.11),
    vd.VentedDisc(288.0, 182.0, 10.0, 37, 6.0, 0.13, -0.1), vd.VentedDisc(288.0, 182.0, 10.0, 37, 25.0, 0.13, 0.11),
])
def test_impossible_discs_are_refused(bad):
    with pytest.raises(ValueError):
        vd.h_vented(bad, 1000)


def test_negative_channel_coefficient_is_refused():
    with pytest.raises(ValueError):
        vd.h_channels(LOTUS, 1000, channel_coeff=-0.01)


def test_edge_discs_are_accepted():
    assert vd.h_vented(vd.VentedDisc(288.0, 182.0, 10.0, 1, 0.0, 0.13, 0.0), 1000) > 0      # one vane, no channels


# ---- boundaries and messages (each pins a mutant the tests above let through) ----
import math as _m  # noqa: E402

import pytest as _pt  # noqa: E402

from suspension import vented_disc as _vd  # noqa: E402

_D = _vd.VentedDisc(288, 182, 10, 37, 6, 0.1321, 0.1174)


def _bad(msg, **kw):
    import dataclasses
    with _pt.raises(ValueError, match="^" + msg.replace("(", r"\(").replace(")", r"\)") + "$"):
        _vd.channel_geometry(dataclasses.replace(_D, **kw))


def test_every_refusal_says_why():
    _bad("need 0 < ring inner diameter < outer diameter (mm)", ring_inner_diameter_mm=288)
    _bad("need a positive gap, at least one vane and a non-negative vane width (mm)", gap_mm=0)
    _bad("need a positive outer area and a non-negative channel area (m²)", outer_area_m2=0)
    _bad("the vanes as given leave no channel between them", vane_width_mm=20)
    with _pt.raises(ValueError, match="^the channel coefficient and the cross-flow gain cannot be negative$"):
        _vd.h_channels(_D, 500, channel_coeff=-0.01)


def test_small_positive_gap_and_ring_are_accepted():
    import dataclasses
    assert _vd.channel_geometry(dataclasses.replace(_D, gap_mm=0.5))[0] > 0
    assert _vd.channel_geometry(dataclasses.replace(_D, ring_inner_diameter_mm=0.5))[0] > 0


def test_air_properties_at_and_beyond_the_table_ends():
    assert _vd.air_properties(300.0) == _pt.approx((0.0263, 15.89e-6, 0.707))
    assert _vd.air_properties(250.0) == _pt.approx((0.0263, 15.89e-6, 0.707))
    assert _vd.air_properties(600.0) == _pt.approx((0.0469, 52.69e-6, 0.685))
    assert _vd.air_properties(700.0) == _pt.approx((0.0469, 52.69e-6, 0.685))


def test_the_cross_flow_turns_mixed_just_above_re_5e5():
    k, nu, pr = _vd.air_properties(0.5 * (100.0 + 25.0) + 273.15)
    u = 500000.5 * nu / 0.288
    got = _vd.h_outer(_D, 0.0, crossflow_ms=u)
    mixed = (0.037 * (u * 0.288 / nu) ** 0.8 - 871.0) * pr ** (1 / 3) * k / 0.288
    assert got == _pt.approx(mixed, rel=1e-9)


def test_the_default_ambient_is_25c():
    assert _vd.h_vented(_D, 900) == _vd.h_vented(_D, 900, t_amb_c=25.0)
    assert _vd.h_vented(_D, 900) != _vd.h_vented(_D, 900, t_amb_c=26.0)
    assert _m.isfinite(_vd.h_vented(_D, 0))


def test_the_default_disc_temperature_is_100c():
    assert _vd.h_channels(_D, 900) == _vd.h_channels(_D, 900, t_disc_c=100.0, t_amb_c=25.0)
    assert _vd.h_channels(_D, 900) != _vd.h_channels(_D, 900, t_disc_c=101.0)
    assert _vd.h_channels(_D, 900) != _vd.h_channels(_D, 900, t_amb_c=26.0)
    assert _vd.h_vented(_D, 900) == _vd.h_vented(_D, 900, t_disc_c=100.0)
    assert _vd.h_vented(_D, 900) != _vd.h_vented(_D, 900, t_disc_c=101.0)
