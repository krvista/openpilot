"""The scalar VM rate limiter must agree with the original NumPy path."""
import math

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car import lateral, rate_limit


def test_rate_limit_endpoints():
  for last in (-179.9, -0.0, 0.0, 0.1, 179.9):
    for delta in (0.01, 0.1, 1.0, 2.5):
      for bound in (last - delta, last + delta):
        for angle in (math.nextafter(bound, -math.inf), bound, math.nextafter(bound, math.inf)):
          expected = rate_limit(angle, last, -delta, delta)
          assert lateral._limit_angle_rate(angle, last, delta).hex() == expected.hex()


@pytest.mark.parametrize("angle, last, delta", [
  (np.float32(0.1), 0.0, 0.1), (0.4, np.float32(0.2), 0.1), (0.4, 0.2, np.float32(0.1)),
  (np.float64(1.1), 0.0, 0.9), (1, 0, 1), (0.1, 1.0, -0.5), (-0.0, 0.0, 0.0),
  (math.nan, 1.0, 0.2), (0.0, math.nan, 0.2), (0.0, 1.0, math.nan), (0.0, 1.0, math.inf),
])
def test_rate_limit_special_inputs(angle, last, delta):
  expected = rate_limit(angle, last, -delta, delta)
  assert lateral._limit_angle_rate(angle, last, delta).hex() == expected.hex()


def test_vm_acceleration_and_rate_limit_conflict(monkeypatch):
  cc = Sim().cc
  delta = min(0.25, cc.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
  monkeypatch.setattr(lateral, "get_max_angle_delta_vm", lambda *args: delta)
  lower = 5.0 - delta
  monkeypatch.setattr(lateral, "get_max_angle_vm", lambda *args: lower)
  assert lateral.apply_steer_angle_limits_vm(6.0, 5.0, 15.0, 3.0, True, cc.params, cc.VM) == lower
  monkeypatch.setattr(lateral, "get_max_angle_vm", lambda *args: math.nextafter(lower, -math.inf))
  assert lateral.apply_steer_angle_limits_vm(6.0, 5.0, 15.0, 3.0, True, cc.params, cc.VM) is None
  assert lateral.apply_steer_angle_limits_vm(6.0, 5.0, 15.0, 3.0, False, cc.params, cc.VM) == 3.0
