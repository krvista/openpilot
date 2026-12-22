"""Phase 128 (report §152, t174; t173 laneloss E, §119.3 2-b): a soft push toward the blinker side starts the model lane
change (desire_helper.py LC_DESIRE_SOFT_*, SoftLaneChangePush; card.py -> carStateSP.laneChangeSoftPush -> modeld).

preLaneChange -> laneChangeStarting needed steeringPressed (EPS 350) toward the blinker. Now also: one blinker on, column
torque (+ = left) toward its side >= 220 Nm for 8 frames in a row at 100 Hz, no torque <= -60 Nm toward the other side in
the last 0.5 s, held 10 frames for the 20 Hz model loop, at >= 45 km/h. Blind-spot / road-edge block, BSM abort and the
steering yield thresholds (350 / 280 / 5) unchanged. Kill: LC_DESIRE_SOFT_NM = 0.0."""
import os
import types

import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from openpilot.cereal import custom, log
from opendbc.car.hyundai.values import CarControllerParams

LCS = log.LaneChangeState
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6


def _dh_mod():
  FakeParams().put("LaneTurnValue", "20"); FakeParams().put_bool("LaneTurnDesire", False); FakeParams().put("AutoLaneChangeTimer", 0)
  from openpilot.selfdrive.controls.lib import desire_helper as dh
  return dh


def _cs(v=80.0, lb=False, rb=False, bsl=False, bsr=False, pressed=False, tq=0.0):
  return types.SimpleNamespace(vEgo=v * KPH, leftBlinker=lb, rightBlinker=rb, leftBlindspot=bsl, rightBlindspot=bsr,
                               steeringPressed=pressed, steeringTorque=tq, brakePressed=False)


def _feed(det, seq, lb=False, rb=True):
  return [det.update(lb, rb, t) for t in seq]


# --- the 100 Hz detector ----------------------------------------------------------------------------------------------

def test_detector_needs_eight_frames_toward_the_blinker():
  dh = _dh_mod()
  d = dh.SoftLaneChangePush()
  out = _feed(d, [0.0] * 60 + [-230.0] * 8 + [0.0] * 15)
  assert out[:67] == [0] * 67 and out[67] == -1           # the 8th frame
  assert out[67:77] == [-1] * 10 and out[77] == 0         # on for 10 frames from the 8th (the 20 Hz model loop sees it)
  d = dh.SoftLaneChangePush()
  assert set(_feed(d, [0.0] * 60 + [-230.0] * 7 + [0.0] * 5 + [-230.0] * 7)) == {0}   # two short runs do not add up
  d = dh.SoftLaneChangePush()
  assert set(_feed(d, [0.0] * 60 + [-219.0] * 200)) == {0}                             # below the threshold


def test_detector_left_side_and_wrong_side():
  dh = _dh_mod()
  d = dh.SoftLaneChangePush()
  assert _feed(d, [0.0] * 60 + [240.0] * 8, lb=True, rb=False)[-1] == 1
  d = dh.SoftLaneChangePush()
  assert set(_feed(d, [0.0] * 60 + [240.0] * 100, lb=False, rb=True)) == {0}         # away from the blinker
  d = dh.SoftLaneChangePush()
  assert set(_feed(d, [0.0] * 60 + [-240.0] * 100, lb=False, rb=False)) == {0}       # no blinker
  d = dh.SoftLaneChangePush()
  assert set(_feed(d, [0.0] * 60 + [-240.0] * 100, lb=True, rb=True)) == {0}         # hazard


def test_detector_hesitation_guard():
  """c7 00:56:10 / c6 23:00:08: a push the other way inside the last 0.5 s blocks the trigger."""
  dh = _dh_mod()
  d = dh.SoftLaneChangePush()
  out = _feed(d, [0.0] * 60 + [80.0] * 5 + [-240.0] * 60)     # +80 (left) with the right blinker, then -240
  first = out.index(-1)
  assert first == 64 + 50                                     # 0.5 s after the last opposite frame
  d = dh.SoftLaneChangePush()
  out = _feed(d, [0.0] * 60 + [-240.0] * 20 + [70.0] + [-240.0] * 30)
  assert out[79] == -1 and out[80] == 0 and set(out[80:]) == {0}   # a push back drops the flag at once
  d = dh.SoftLaneChangePush()
  assert _feed(d, [0.0] * 60 + [59.0] * 5 + [-240.0] * 8)[-1] == -1   # below 60 Nm is not a push back


def test_detector_blinker_change_resets_and_kill():
  dh = _dh_mod()
  d = dh.SoftLaneChangePush()
  _feed(d, [-240.0] * 20)
  assert d.update(True, False, -240.0) == 0                   # side change: count restarts, the held flag is gone
  keep = dh.LC_DESIRE_SOFT_NM
  try:
    dh.LC_DESIRE_SOFT_NM = 0.0
    d = dh.SoftLaneChangePush()
    assert set(_feed(d, [-500.0] * 100)) == {0}
  finally:
    dh.LC_DESIRE_SOFT_NM = keep


# --- the desire helper ------------------------------------------------------------------------------------------------

def _pre(dh, v=80.0, rb=True, lb=False):
  DH = dh.DesireHelper()
  DH.update(_cs(v=v), True, 0.0)
  DH.update(_cs(v=v, lb=lb, rb=rb), True, 0.0)
  assert DH.lane_change_state == LCS.preLaneChange
  return DH


def test_soft_push_starts_the_lane_change():
  dh = _dh_mod()
  DH = _pre(dh)
  DH.update(_cs(rb=True, tq=-260.0), True, 0.0)               # 260 Nm, no EPS flag, no soft flag: HEAD waits
  assert DH.lane_change_state == LCS.preLaneChange
  DH.update(_cs(rb=True, tq=-260.0), True, 0.0, soft_push=-1)
  assert DH.lane_change_state == LCS.laneChangeStarting and DH.desire == log.Desire.laneChangeRight
  DH = _pre(dh, rb=False, lb=True)
  DH.update(_cs(lb=True, tq=260.0), True, 0.0, soft_push=1)
  assert DH.lane_change_state == LCS.laneChangeStarting and DH.desire == log.Desire.laneChangeLeft


def test_no_soft_restart_at_the_end_of_a_change():
  """c3 18:59:53-58 (63 km/h, right): a double change; at the end of the second one laneChangeStarting fell back to
  preLaneChange (prob < 0.02, blinker still on) while the driver still pushed (-285 Nm) and the soft flag was held. It
  must not start a third change; a later FRESH push (flag 0, then >= 220 Nm for 8 frames) still starts one."""
  dh = _dh_mod()
  DH = _pre(dh)
  det = dh.SoftLaneChangePush()
  tq = [-285.0] * 600                                 # pushing through the whole change and past its end
  states = []
  for k, t in enumerate(tq):
    f = det.update(False, True, t)
    if k % 5 == 0:                                    # the 20 Hz model loop
      prob = 0.5 if k < 400 else 0.0                  # the model ends the change at 4 s
      DH.update(_cs(rb=True, tq=t), True, prob, soft_push=f)
      states.append(DH.lane_change_state)
  start = states.index(LCS.laneChangeStarting)
  assert start <= 2                                   # the first (soft) start, 8 frames into the push
  back = states.index(LCS.preLaneChange, start)       # 2 -> 1 with the blinker on, the flag still held
  assert back >= 80
  assert f == -1 and set(states[back:]) == {LCS.preLaneChange}   # no restart while the old push is held
  for k, t in enumerate([0.0] * 30 + [-260.0] * 12):  # let go, then a fresh push
    f = det.update(False, True, t)
    if k % 5 == 0:
      DH.update(_cs(rb=True, tq=t), True, 0.0, soft_push=f)
  assert DH.lane_change_state == LCS.laneChangeStarting and DH.desire == log.Desire.laneChangeRight


def test_press_restart_unchanged():
  """The press path keeps HEAD's behaviour on a return to preLaneChange (the fresh-push rule is the soft path only)."""
  dh = _dh_mod()
  DH = _pre(dh)
  DH.update(_cs(rb=True, tq=-400.0, pressed=True), True, 0.5)
  assert DH.lane_change_state == LCS.laneChangeStarting
  for _ in range(40):
    DH.update(_cs(rb=True), True, 0.5)
  DH.update(_cs(rb=True), True, 0.0, soft_push=-1)
  assert DH.lane_change_state == LCS.preLaneChange and not DH.soft_armed
  DH.update(_cs(rb=True, tq=-400.0, pressed=True), True, 0.0, soft_push=-1)
  assert DH.lane_change_state == LCS.laneChangeStarting


def test_soft_push_must_match_the_direction():
  dh = _dh_mod()
  DH = _pre(dh)
  DH.update(_cs(rb=True), True, 0.0, soft_push=1)
  assert DH.lane_change_state == LCS.preLaneChange


def test_soft_push_speed_floor_press_path_unchanged():
  dh = _dh_mod()
  DH = _pre(dh, v=40.0)
  DH.update(_cs(v=40.0, rb=True, tq=-260.0), True, 0.0, soft_push=-1)   # 40 km/h: junction-turn speeds, no soft start
  assert DH.lane_change_state == LCS.preLaneChange
  DH.update(_cs(v=40.0, rb=True, tq=-400.0, pressed=True), True, 0.0)  # the EPS press still starts it (20 mph minimum)
  assert DH.lane_change_state == LCS.laneChangeStarting


def test_blind_spot_and_road_edge_still_block():
  dh = _dh_mod()
  DH = _pre(dh)
  DH.update(_cs(rb=True, bsr=True), True, 0.0, soft_push=-1)
  assert DH.lane_change_state == LCS.preLaneChange
  DH.update(_cs(rb=True), True, 0.0, False, True, soft_push=-1)       # right road edge
  assert DH.lane_change_state == LCS.preLaneChange
  DH.update(_cs(rb=True), True, 0.0, soft_push=-1)
  assert DH.lane_change_state == LCS.laneChangeStarting


def test_kill_switch():
  dh = _dh_mod()
  keep = dh.LC_DESIRE_SOFT_NM
  try:
    dh.LC_DESIRE_SOFT_NM = 0.0
    DH = _pre(dh)
    for _ in range(20):
      DH.update(_cs(rb=True, tq=-300.0), True, 0.0, soft_push=-1)
    assert DH.lane_change_state == LCS.preLaneChange
  finally:
    dh.LC_DESIRE_SOFT_NM = keep


def test_default_argument_is_head():
  """Callers that pass no soft_push (stock modeld, tests) behave as before."""
  dh = _dh_mod()
  DH = _pre(dh)
  for _ in range(20):
    DH.update(_cs(rb=True, tq=-340.0), True, 0.0)
  assert DH.lane_change_state == LCS.preLaneChange


def test_model_rate_sees_the_shortest_qualifying_push():
  """The detector runs at 100 Hz, the desire helper at 20 Hz: an 8-frame run is seen at every sampling phase."""
  dh = _dh_mod()
  for phase in range(5):
    det = dh.SoftLaneChangePush()
    DH = _pre(dh)
    seq = [0.0] * 100 + [-230.0] * 8 + [0.0] * 20
    started = False
    for i, t in enumerate(seq):
      sp = det.update(False, True, t)
      if i % 5 == phase:
        DH.update(_cs(rb=True, tq=t), True, 1.0, soft_push=sp)
        started = started or DH.lane_change_state == LCS.laneChangeStarting
    assert started, phase


def test_c7_00_58_50_trace():
  """c7 00:58:50.8 KST (57 km/h, right blinker): +62..+131 at the blinker edge, then -60..-352 with no EPS flag. HEAD
  stayed in preLaneChange; the soft push starts the change about 1 s after the blinker."""
  dh = _dh_mod()
  # 10 Hz log samples, held 10 frames each (sample order as logged, 00:58:50.82 .. 00:58:53.56)
  tq10 = [131, 4, 62, -95, -60, -112, -85, -119, -182, -156, -229, -307, -352, -319, -342, -292, -226, -220, -240, -227,
          -222, -202, -187, -160, -178, -117, -16, 87]
  det = dh.SoftLaneChangePush(); DH = _pre(dh, v=57.0); start = None
  for k, t in enumerate(x for x in tq10 for _ in range(10)):
    sp = det.update(False, True, float(t))
    if k % 5 == 0:
      DH.update(_cs(v=57.0, rb=True, tq=float(t)), True, 0.0, soft_push=sp)
      if start is None and DH.lane_change_state == LCS.laneChangeStarting:
        start = k
  assert start is not None and 100 <= start <= 125


def test_yield_thresholds_unchanged():
  src = open(os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/values.py")).read()
  assert "self.STEER_THRESHOLD = 350  # angle-control" in src
  assert CarControllerParams.FAST_RETURN_TOP_NM == 280.0
  cs = open(os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/carstate.py")).read()
  assert cs.count("self.update_steering_pressed(abs(ret.steeringTorque) > steer_threshold, 5)") == 1


# --- plumbing ---------------------------------------------------------------------------------------------------------

def test_schema_field():
  f = custom.CarStateSP.schema.fields["laneChangeSoftPush"]
  assert f.proto.ordinal.explicit == 7
  s = custom.CarStateSP.new_message(); s.laneChangeSoftPush = -1
  with custom.CarStateSP.from_bytes(s.to_bytes()) as r:
    assert r.laneChangeSoftPush == -1
  assert custom.CarStateSP.new_message().laneChangeSoftPush == 0


@pytest.mark.parametrize("path", ["openpilot/sunnypilot/modeld_v2/modeld.py", "openpilot/selfdrive/modeld/modeld.py"])
def test_modeld_passes_the_flag(path):
  src = open(os.path.join(ROOT, path)).read()
  assert '"carStateSP"])' in src
  assert "soft_push = int(sm['carStateSP'].laneChangeSoftPush) if sm.seen['carStateSP'] else 0" in src
  assert "soft_push=soft_push)" in src


def test_card_publishes_the_flag():
  src = open(os.path.join(ROOT, "openpilot/selfdrive/car/card.py")).read()
  assert "self.lc_soft_push = SoftLaneChangePush()" in src
  assert ("CS_SP.laneChangeSoftPush = self.lc_soft_push.update(bool(CS.leftBlinker), bool(CS.rightBlinker), "
          "float(CS.steeringTorque))") in src
