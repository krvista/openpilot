"""Phase 116 (route c0 12-02): a stale road latch is released by a straight drive at road speed.
A parking latch armed after the car had been on the road (mid-route / arrival - not a departure) whose wheel has stayed
below PARKING_V2_STALE_QUIET_DEG (90 deg) for PARKING_V2_STALE_QUIET_FRAMES (60 s) is released by
PARKING_V2_STALE_FRAMES (3 s) at >= 20 km/h with |wheel| < 30 deg and the request within 10 deg - no lane condition.
Kill: PARKING_V2_STALE_FRAMES = 0."""
import pytest

from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import Sim

KPH = 1 / 3.6


@pytest.fixture(autouse=True)
def params():
  saved = (P.PARKING_V2_STALE_FRAMES, P.PARKING_V2_STALE_QUIET_FRAMES, P.PARKING_V2_ENGAGED_FRAMES)
  yield
  P.PARKING_V2_STALE_FRAMES, P.PARKING_V2_STALE_QUIET_FRAMES, P.PARKING_V2_ENGAGED_FRAMES = saved


def drive(s, n, mads=True, **kw):
  kw.setdefault("wheel", 0.0); kw.setdefault("cmd", kw["wheel"])
  for _ in range(n):
    s.cc._cc_sp.mads.enabled = mads
    s.step(**kw)
  return bool(s.cc.parking_mode_active)


def road_latch(wait=6100):
  """c0 07:36:59: MADS on for a while, on the road, then a 330 deg turn in a queue arms the latch, then a long stop."""
  s = Sim()
  assert not drive(s, 1500, v=45 * KPH)                                  # on the road with MADS: road context
  assert s.cc.road_context
  assert drive(s, 400, v=2 * KPH, wheel=-330.0)                           # tight turn at walking pace: latched
  assert s.cc.parking_road_armed and not s.cc.parking_engaged
  assert drive(s, wait, v=0.0, wheel=4.0)                                 # stopped in the queue, wheel straight
  return s


def test_shipped():
  assert P.PARKING_V2_STALE_FRAMES == 300 and P.PARKING_V2_STALE_QUIET_FRAMES == 6000
  assert P.PARKING_V2_STALE_MIN_MS == pytest.approx(20 / 3.6) and P.PARKING_V2_STALE_QUIET_DEG == 90.0


def test_stale_road_latch_released_after_3_s_straight_at_road_speed():
  s = road_latch()
  assert drive(s, 299, v=25 * KPH, lane_prob_min=0.2)                     # unmarked road, < 3 s: still latched
  assert not drive(s, 2, v=25 * KPH, lane_prob_min=0.2)
  assert not drive(s, 3000, v=0.0, wheel=0.0)                             # stopping again does not re-arm it


def test_quiet_counts_from_the_last_big_wheel():
  s = road_latch(wait=3000)                                               # 30 s since the turn
  assert drive(s, 400, v=25 * KPH)
  s = road_latch()
  drive(s, 50, v=3 * KPH, wheel=95.0)                                     # a 95 deg turn restarts the 60 s
  drive(s, 100, v=0.0, wheel=0.0)
  assert drive(s, 400, v=25 * KPH)


@pytest.mark.parametrize("kw", [dict(v=19 * KPH), dict(wheel=35.0), dict(cmd=11.0)])
def test_conditions(kw):
  s = road_latch()
  a = dict(v=25 * KPH); a.update(kw)
  assert drive(s, 600, **a)


def test_departure_latch_not_released():
  P.PARKING_V2_ENGAGED_FRAMES = 10 ** 9                                   # no Phase 103 release (never reached)
  s = Sim()
  assert drive(s, 400, v=0.0, gear='park')                                # departure from P: no road context
  assert not s.cc.parking_road_armed
  assert drive(s, 7000, v=0.0, wheel=0.0)
  assert drive(s, 600, v=25 * KPH)                                        # car-park aisle at 25 km/h: still latched


def test_kill():
  P.PARKING_V2_STALE_FRAMES = 0
  s = road_latch()
  assert drive(s, 600, v=25 * KPH)                                        # Phase 103 / 76 rules only
  assert not drive(s, 300, v=31 * KPH)
