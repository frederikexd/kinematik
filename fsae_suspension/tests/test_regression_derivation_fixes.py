"""Regressions for two places where the code disagreed with the physics it states.

1. throttle_dynamics.throttle_flow_area: a thin butterfly plate tilted theta from
   closed blocks its projection A cos(theta), so the open area is A (1 - cos theta).
   The code computed sin^2(theta), 1.9x the area at 30 deg.
2. brakes.RotorThermalModel: fric_to_rotor of the braking heat goes into the ring
   and the rest into the pad; the pad share was dropped. All of the heat must now
   enter the network (energy is conserved).
"""
import math

import numpy as np
import pytest

from suspension import brakes as B
from suspension import throttle_dynamics as td


@pytest.mark.parametrize("deg", [10.0, 30.0, 45.0, 60.0, 90.0])
def test_open_area_is_bore_less_plate_projection(deg):
    th = math.radians(deg)
    # no leak: the pure geometric law
    assert td.throttle_flow_area(th, 1.0, 0.0) == pytest.approx(1.0 - math.cos(th), rel=1e-12)


def test_open_area_at_30_deg_is_not_sin_squared():
    a = td.throttle_flow_area(math.radians(30.0), 1.0, 0.0)
    assert a == pytest.approx(0.1340, abs=1e-4)
    assert a < 0.2          # sin^2(30 deg) = 0.25 was the old, wrong value


def _model(**kw):
    geom = B.RotorGeometry()
    cmap = B.ConvectiveMap(np.array([0.0, 30.0]), np.zeros(2), np.zeros(2), np.zeros(2))
    params = B.RotorThermalParams(enable_radiation=False, fluid_to_ambient_w_k=0.0, **kw)
    return B.RotorThermalModel(geom, cmap=cmap, params=params), geom, params


def test_rotor_network_conserves_braking_energy():
    """No convection, radiation or caliper-to-air loss: every joule of braking heat
    must be stored in the five nodes. The only remaining leak is the hub's fixed
    8 W/K to ambient, which is accounted for separately below."""
    model, geom, p = _model()
    t = np.linspace(0.0, 4.0, 81)
    q = np.full_like(t, 20_000.0)                    # 20 kW into one rotor for 4 s
    v = np.full_like(t, 15.0)
    r = model.simulate(t, q, v)
    E_in = float(np.sum(q[1:] * np.diff(t)))         # the model holds q[s] over (t[s-1], t[s]]
    Ta = p.ambient_c
    C_ring = geom.ring_thermal_capacity_j_per_k()
    C_hat = geom.hat_thermal_capacity_j_per_k()
    stored = (C_ring * (r.ring_temp_c[-1] - Ta) + C_hat * (r.hat_temp_c[-1] - Ta)
              + p.c_caliper_j_k * (r.caliper_temp_c[-1] - Ta) + p.c_fluid_j_k * (r.fluid_temp_c[-1] - Ta))
    # The hub node is not returned; bound its share by the hat-to-hub conduction it
    # can have received, which over 4 s from ambient is small next to E_in.
    hub_max = p.k_hat_hub * float(np.max(r.hat_temp_c) - Ta) * 4.0
    assert E_in - hub_max <= stored <= E_in * (1 + 1e-6)


def test_pad_share_heats_the_caliper_directly():
    """With the ring-to-caliper path cut, the caliper still heats, at the pad share
    over its capacity, the slope the dropped term used to hide."""
    model, geom, p = _model(k_pad_caliper=0.0, k_caliper_fluid=0.0)
    t = np.linspace(0.0, 2.0, 41)
    q = np.full_like(t, 10_000.0)
    r = model.simulate(t, q, np.full_like(t, 15.0))
    expected = (1.0 - p.fric_to_rotor) * 10_000.0 * 2.0 / p.c_caliper_j_k
    assert r.caliper_temp_c[-1] - p.ambient_c == pytest.approx(expected, rel=1e-9)
