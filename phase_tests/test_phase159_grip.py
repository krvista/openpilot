"""The compact grip tables must reproduce the original scalar interpolation exactly."""
import math

import pytest

from phase_tests.harness import ccmod


@pytest.mark.parametrize("name, speeds, values", [
  ("FLOOR35", [40, 60, 80, 140], [0.08, 0.03, 0.03, 0.03]),
  ("FULL35", [40, 60, 120], [110.0, 80.0, 80.0]),
])
def test_grip_schedule(name, speeds, values):
  params = ccmod.CarControllerParams
  axis = getattr(params, f"ACIGAIN_GRIP_{name}_SPEEDS_KPH")
  levels = getattr(params, f"ACIGAIN_GRIP_{name}_V")
  assert len(axis) == len(levels) == 2
  samples = [i / 10 for i in range(-50, 2501)]
  for knot in speeds:
    samples.extend((math.nextafter(knot, -math.inf), math.nextafter(knot, math.inf)))
  for speed in samples:
    assert ccmod._interp(speed, axis, levels) == ccmod._interp(speed, speeds, values)
