"""Phase 110 (t160): LaneTurnDesire checked, NOT shipped ON (verification only, no behaviour change).

What the param does (lane_turn_desire.py + desire_helper.py): with exactly one blinker, no BSM on that side and
v < min(LaneTurnValue, 20 mph) (32.19 km/h at the owner's 20 / the cap; default 19 mph = 30.6 km/h) the model gets
turnLeft / turnRight every frame - no hysteresis, no junction context. Lane changes cannot start below 20 mph
(LANE_CHANGE_SPEED_MIN), so a blinker lane change below ~32 km/h gets the TURN desire; Phase 80d only keeps a lane change
that started above the speed. Logs (t160 ltd/b3, LaneTurnDesire=1 / LaneTurnValue=20 on every logged route 97-bf): of 28
steered LTD episodes 17 were lane-change-like (heading < 25 deg), the model went into turn desire in 82 % of them and the
wheel reached >= 30 deg toward the blinker in 35 % (blinker lane changes at 32-50 km/h: 5 %). The default stays "0"."""
import types

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from openpilot.cereal import log
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LCS = log.LaneChangeState
KPH = 1 / 3.6


def _cs(kph, lb=False, rb=False, bsl=False, bsr=False, pressed=False, tq=0.0):
  return types.SimpleNamespace(vEgo=kph * KPH, leftBlinker=lb, rightBlinker=rb, leftBlindspot=bsl, rightBlindspot=bsr,
                               steeringPressed=pressed, steeringTorque=tq, brakePressed=False)


def _dh(enabled=True, value="20"):
  FakeParams().put("LaneTurnValue", value); FakeParams().put_bool("LaneTurnDesire", enabled); FakeParams().put("AutoLaneChangeTimer", 0)
  from openpilot.selfdrive.controls.lib import desire_helper as dh
  return dh.DesireHelper()


def test_default_stays_off():
  keys = open(os.path.join(ROOT, "openpilot/common/params_keys.h")).read()
  assert '{"LaneTurnDesire", {PERSISTENT | BACKUP, BOOL, "0"}}' in keys


def test_speed_threshold_is_capped_at_20_mph():
  for value, below, above in (("20", 32.0, 32.4), ("19", 30.4, 30.8), ("40", 32.0, 32.4)):
    DH = _dh(value=value)
    DH.update(_cs(below, lb=True), True, 0.0)
    assert DH.desire == log.Desire.turnLeft, value
    DH.update(_cs(above, lb=True), True, 0.0)
    assert DH.desire != log.Desire.turnLeft, value


def test_bsm_side_and_both_blinkers_give_no_turn():
  DH = _dh()
  DH.update(_cs(20, rb=True, bsr=True), True, 0.0)
  assert DH.desire == log.Desire.none
  DH.update(_cs(20, lb=True, rb=True), True, 0.0)
  assert DH.desire == log.Desire.none
  DH.update(_cs(20, rb=True), True, 0.0)
  assert DH.desire == log.Desire.turnRight


def test_off_gives_no_turn_desire():
  DH = _dh(enabled=False)
  for _ in range(3):
    DH.update(_cs(20, lb=True), True, 0.0)
  assert DH.desire == log.Desire.none and DH.lane_change_state == LCS.off


def test_a_slow_blinker_lane_change_gets_the_turn_desire():
  # the misfire case checked on the logs: below 20 mph no lane change can start, so a blinker meant as a lane change
  # (and a nudge toward it) is fed to the model as a turn
  DH = _dh()
  DH.update(_cs(25), True, 0.0)
  DH.update(_cs(25, lb=True), True, 0.0)
  DH.update(_cs(25, lb=True, pressed=True, tq=400.0), True, 0.0)
  assert DH.lane_change_state == LCS.off and DH.desire == log.Desire.turnLeft


def test_lane_change_started_above_the_speed_keeps_its_desire():   # Phase 80d, unchanged
  DH = _dh()
  DH.update(_cs(40), True, 0.0); DH.update(_cs(40, lb=True), True, 0.0)
  DH.update(_cs(40, lb=True, pressed=True, tq=400.0), True, 0.0)
  assert DH.lane_change_state == LCS.laneChangeStarting
  DH.update(_cs(25, lb=True), True, 1.0)
  assert DH.desire == log.Desire.laneChangeLeft
