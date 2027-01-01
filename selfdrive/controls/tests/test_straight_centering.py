import math

import pytest

from cereal import car, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.straight_centering import DEADBAND, KP, MAX_LAT_ACCEL, PRESS_HOLD, SLEW, StraightCentering
from openpilot.selfdrive.controls.tests.test_curve_centering import make_model

V = 22.


def cs(v=V, **kwargs):
  return car.CarState.new_message(vEgo=v, **kwargs)


def run(sc, offset, seconds=3., c=None, lat_accel=0., active=True, **kwargs):
  """The car `offset` m right of the lane centre on a constant road -> correction (m/s^2, + = right)."""
  c = c or cs()
  md = make_model(c.vEgo, lat_accel, offset, **kwargs)
  out = 0.
  for i in range(round(seconds / DT_CTRL)):
    out = sc.update(active, md, i % 5 == 0, c, lat_accel / c.vEgo ** 2)
  return out * c.vEgo ** 2


@pytest.mark.parametrize("side", [1., -1.])
def test_steers_back_to_the_centre(side):
  out = run(StraightCentering(), 0.3 * side)
  assert out * side < 0.
  assert abs(abs(out) - (KP * 0.3 - DEADBAND)) < 0.003


def test_small_offsets_are_left_alone():
  assert run(StraightCentering(), 0.12) == 0.
  assert run(StraightCentering(), -0.12) == 0.


def test_limits():
  sc = StraightCentering()
  md = make_model(V, 0., 1.0)
  last = 0.
  for i in range(400):
    out = sc.update(True, md, i % 5 == 0, cs(), 0.) * V ** 2
    assert abs(out) <= MAX_LAT_ACCEL + 1e-9 and abs(out - last) <= SLEW + 1e-9
    last = out
  assert abs(last + MAX_LAT_ACCEL) < 1e-6


def test_drift_is_caught_before_the_offset():
  # centred, but heading right at 0.2 m/s: the lines slope to the left
  sc, md = StraightCentering(), make_model(V, 0., 0.)
  for i in (1, 2):
    line = md.laneLines[i]
    line.y = [y - 0.2 / V * x for x, y in zip(line.x, line.y, strict=True)]
  for i in range(10):
    out = sc.update(True, md, i % 5 == 0, cs(), 0.)
  assert out < 0.


def test_follows_the_shifted_frame_and_the_edge_target():
  sc = StraightCentering()
  sc.set_shift(0.3)  # the image is shifted left by 0.3 m: a model-frame offset of 0.3 m is the centre
  assert run(sc, 0.3) == 0.
  sc = StraightCentering()
  sc.set_shift(0.12, 0.12)  # asked for by a near right road edge: 0.25 m left of the centre is 0.13 m left of the target
  assert run(sc, -0.25 + 0.12) == 0.
  assert run(sc, 0.10 + 0.12) < 0.


def test_off_in_curves():
  assert run(StraightCentering(), 0.3, lat_accel=0.7) == 0.
  assert run(StraightCentering(), 0.3, lat_accel=-0.7) == 0.
  assert abs(run(StraightCentering(), 0.3, lat_accel=0.4)) < abs(run(StraightCentering(), 0.3))


@pytest.mark.parametrize("kwargs", [dict(c=cs(leftBlinker=True)), dict(c=cs(rightBlinker=True)), dict(c=cs(steeringPressed=True)), dict(c=cs(v=10.)),
                                    dict(c=cs(leftBlindspot=True)), dict(prob=0.3), dict(width=5.), dict(active=False),
                                    dict(lane_change=log.LaneChangeState.laneChangeStarting)])
def test_gates(kwargs):
  sc = StraightCentering()
  assert run(sc, 0.3) < 0.  # was on: lets go quickly
  assert run(sc, 0.3, seconds=0.3, **kwargs) == 0.


def test_car_alongside_on_the_other_side():
  assert run(StraightCentering(), 0.3, c=cs(rightBlindspot=True)) < 0.


@pytest.mark.parametrize("press", [1., -1.])
def test_not_against_the_last_press(press):
  # steeringTorque + = left. The driver puts the car to that side and lets go
  sc = StraightCentering()
  held = -0.3 * press
  run(sc, held, seconds=1., c=cs(steeringPressed=True, steeringTorque=200. * press))
  assert run(sc, held, seconds=PRESS_HOLD - 0.1) == 0.
  assert run(sc, held, seconds=1.) * held < 0.
  # the same way as the press it may help at once
  sc = StraightCentering()
  run(sc, -held, seconds=1., c=cs(steeringPressed=True, steeringTorque=200. * press))
  assert run(sc, -held, seconds=1.) * held > 0.


def test_bad_input_is_dropped():
  sc = StraightCentering()
  assert run(sc, 0.3) < 0.
  md = make_model(V, 0., 0.3)
  md.laneLines[1].y = [math.nan] * 33
  for i in range(50):
    assert math.isfinite(sc.update(True, md, i % 5 == 0, cs(), 0.))
  assert sc.lat_accel == 0.
  assert sc.update(True, md, True, cs(), math.nan) == 0.
  assert sc.update(True, log.ModelDataV2.new_message(), True, cs(), 0.) == 0.
  assert run(sc, 0.3) < 0.


def test_disabled():
  assert run(StraightCentering(False), 0.5) == 0.
