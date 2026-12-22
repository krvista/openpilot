"""Phase 91: the low-speed 0.1 deg command hold is removed from the angle smoothing."""
import pytest

from opendbc.car.hyundai.carcontroller import sp_smooth_angle
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.scalar import interp as _interp


def alpha(v):
  return min(float(_interp(v, P.SMOOTHING_ANGLE_VEGO_MATRIX, P.SMOOTHING_ANGLE_ALPHA_MATRIX)), 1.0)


def test_constants_are_gone():
  assert not hasattr(P, "SMOOTHING_ANGLE_DEADBAND_DEG")
  assert not hasattr(P, "SMOOTHING_ANGLE_DEADBAND_MAX_VEGO")


@pytest.mark.parametrize("v", [1.0, 5.0, 10.9, 11.0, 15.0, 30.0])
@pytest.mark.parametrize("gap", [0.01, 0.05, 0.099, 0.1, 0.5, -0.05, -0.5])
def test_plain_ema_at_every_speed(v, gap):
  last = 12.0
  assert sp_smooth_angle(v, last + gap, last) == pytest.approx(last + gap * alpha(v), abs=1e-12)


def test_small_steps_converge_instead_of_holding():
  x = 0.0
  for _ in range(200):
    x = sp_smooth_angle(5.0, 0.09, x)       # was held at 0.0 for ever
  assert x == pytest.approx(0.09, abs=1e-3)


def test_no_step_at_the_old_speed_edge():
  a = sp_smooth_angle(10.99, 10.05, 10.0); b = sp_smooth_angle(11.01, 10.05, 10.0)
  assert abs(a - b) < 1e-3


# car-controller level: the Phase 12b / 32 backlash band in front of the EMA is unchanged by Phase 91
@pytest.mark.parametrize("v,band", [(5.0, 0.50), (10.0, 0.29), (12.0, 0.15)])
def test_backlash_band_in_front_of_the_ema_still_absorbs_small_changes(v, band):
  from phase_tests.harness import Sim
  assert list(P.CMD_HYSTERESIS_SPEEDS_MS)[:2] == [7.0, 12.0] and list(P.CMD_HYSTERESIS_V)[:2] == [0.50, 0.15]  # Phase 100 adds >= 70 km/h
  s = Sim()
  for _ in range(300):
    s.step(v=v, cmd=0.0, wheel=0.0)
  for _ in range(300):
    s.step(v=v, cmd=0.09, wheel=0.0)            # inside the band around 0: never reaches the EMA
  assert s.cc.apply_angle_last == pytest.approx(0.0, abs=1e-6)
  for _ in range(600):
    s.step(v=v, cmd=10.0, wheel=10.0)
  low = s.cc.apply_angle_last
  assert low == pytest.approx(10.0 - band, abs=0.005)                # settles on the lower edge of the band
  for _ in range(300):
    s.step(v=v, cmd=10.09, wheel=10.0)
  assert s.cc.apply_angle_last == pytest.approx(low + 0.09, abs=0.005)   # pushing the edge: passes in full (was held below 0.1 deg)
  tx = s.tx_angle()
  for _ in range(300):
    s.step(v=v, cmd=10.04, wheel=10.0)          # back inside the band: absorbed
    assert s.tx_angle() == tx
  assert s.cc.apply_angle_last == pytest.approx(low + 0.09, abs=0.005)
