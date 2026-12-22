"""Phase 105 (report 140): no learning while a hand is on the wheel.

The two learning states of the lateral chain - the lane-centre integral (_lc_i) and the Phase 83 usual spot (_lc_usual) -
are held exactly while a hand is on (EPS flag, carStateSP.handFlags HAND_ON / HAND_PRESS, or HAND_HOD) and for
LEARN_FREEZE_QUIET_S after it. HOD only ever holds learning: it never changes the command by itself. The car controller
publishes the hand flags (output only); card.py adds the HOD bit."""
import math
import os
import types

import pytest

from phase_tests.harness import Sim
from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests import test_noncontrol_controlsd_state as H
from phase_tests.test_phase89 import ctl_model
from opendbc.car.hyundai.values import CarControllerParams as P
import opendbc.car.hyundai.carcontroller as ccmod
import openpilot.selfdrive.controls.controlsd as cd
from openpilot.sunnypilot.selfdrive.controls import controlsd_ext as cx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
QUIET = int(round(cd.LEARN_FREEZE_QUIET_S / cd.DT_CTRL))


@pytest.fixture
def switches():
  keep = cd.LEARN_FREEZE_HANDS, cd.LEARN_FREEZE_HOD
  yield
  cd.LEARN_FREEZE_HANDS, cd.LEARN_FREEZE_HOD = keep


def drive(s, n, flags=lambda i: 0, pressed=lambda i: False, centre=0.25, k=0.0, rec=None):
  """straight road, the car `centre` m off the lane centre (the integral learns), hand flags / EPS flag per frame"""
  cs = s.sm['carState']; cs.vEgo = 25.0
  m = ctl_model(k, centre=centre)
  s.sm.logMonoTime['modelV2'] = 1
  out = []
  for i in range(n):
    cs.steeringPressed = bool(pressed(i))
    fi = flags(i)
    s.get_hand_flags = (lambda sm, f=fi: f)
    s.sm['modelV2'] = m
    CC, _ = cd.Controls.state_control(s)
    out.append((float(CC.actuators.curvature), s._lc_i, s._lc_usual, s._learn_frozen))
  return out


def test_kill_switch_identity(switches):
  cd.LEARN_FREEZE_HANDS = False
  ref = drive(H.mk_controls(), 1200, pressed=lambda i: 300 <= i < 500)
  got = drive(H.mk_controls(), 1200, flags=lambda i: 7 if 600 <= i < 900 else 0, pressed=lambda i: 300 <= i < 500)
  assert [r[0] for r in got] == [r[0] for r in ref] and [r[1] for r in got] == [r[1] for r in ref]
  cd.LEARN_FREEZE_HANDS = True                                         # on, but no hand ever: identical to off
  quiet = drive(H.mk_controls(), 1200)
  cd.LEARN_FREEZE_HANDS = False
  assert quiet == drive(H.mk_controls(), 1200)


@pytest.mark.parametrize("flag", [cd.HAND_ON, cd.HAND_PRESS, cd.HAND_HOD, "eps"])
def test_learning_is_held_while_a_hand_is_on(switches, flag):
  s = H.mk_controls()
  drive(s, 400)                                                        # learn a little first (warm-up of the usual spot)
  i0, u0 = s._lc_i, s._lc_usual
  assert i0 != 0.0 and u0 is not None
  if flag == "eps":
    out = drive(s, 400, pressed=lambda i: True, centre=0.35)           # (< LANE_AVOID_RESET_S: the usual spot is kept)
  else:
    out = drive(s, 500, flags=lambda i: flag, centre=0.35)
  assert all(r[1] == i0 and r[2] == u0 and r[3] for r in out)          # exactly held: no update, no bleed
  after = drive(s, QUIET + 50, centre=0.35)   # (within the avoidance band of the usual spot, so the integral runs)
  assert all(r[1] == i0 for r in after[:QUIET - 1])                    # still held for the quiet period
  assert after[-1][1] != i0 and after[-1][2] != u0                     # then learns again


def test_without_the_phase_the_hand_is_learnt(switches):
  cd.LEARN_FREEZE_HANDS = False
  s = H.mk_controls()
  drive(s, 400)
  i0 = s._lc_i
  drive(s, 500, flags=lambda i: cd.HAND_ON, centre=0.6)
  assert abs(s._lc_i) > abs(i0) * 1.5                                  # HEAD learnt the driver's push


def test_the_usual_spot_is_not_started_from_a_hand_held_position(switches):
  s = H.mk_controls()
  out = drive(s, 200, flags=lambda i: cd.HAND_ON, centre=0.6)
  assert all(r[2] is None for r in out) and s._lc_i == 0.0
  drive(s, QUIET + 1)
  assert s._lc_usual is not None


def test_hod_only_holds_learning_never_steering(switches):
  """with the integral off (KI = 0) the HOD bit changes nothing in the command; with LEARN_FREEZE_HOD off it is ignored"""
  keep = cd.LANE_CENTER_KI
  try:
    cd.LANE_CENTER_KI = 0.0
    hod = drive(H.mk_controls(), 900, flags=lambda i: cd.HAND_HOD if i % 300 < 200 else 0, centre=0.4)
    none = drive(H.mk_controls(), 900, centre=0.4)
    assert [r[0] for r in hod] == [r[0] for r in none]
  finally:
    cd.LANE_CENTER_KI = keep
  cd.LEARN_FREEZE_HOD = False
  a = drive(H.mk_controls(), 600, flags=lambda i: cd.HAND_HOD)
  b = drive(H.mk_controls(), 600)
  assert a == b


def test_hand_flags_missing_or_stale_read_as_none():
  class _S(dict):
    alive = {'carStateSP': True}
    seen = {'carStateSP': True}
  sp = types.SimpleNamespace(handFlags=5)
  assert cx.ControlsExt.get_hand_flags(_S(carStateSP=sp)) == 5
  stale = _S(carStateSP=sp); stale.alive = {'carStateSP': False}
  assert cx.ControlsExt.get_hand_flags(stale) == 0
  assert cx.ControlsExt.get_hand_flags(H._SM({})) == 0                  # a SubMaster without the service
  old = _S(carStateSP=types.SimpleNamespace())                          # a log / schema without the field
  assert cx.ControlsExt.get_hand_flags(old) == 0


def test_car_controller_hand_flags():
  sim = Sim()
  for _ in range(200):
    sim.step(v=25.0, tq=0.0, wheel=0.0, cmd=0.0)
  assert sim.cc.hand_flags == 0
  for _ in range(5):
    sim.step(v=25.0, tq=P.HAND_ON_NM + 120.0, wheel=0.0, cmd=0.0)    # above the hold estimate + HAND_ON_NM, below 350
  assert sim.cc.hand_flags & ccmod.HF_TORQUE and sim.cc.hand_flags & ccmod.HF_HAND
  assert not sim.cc.hand_flags & ccmod.HF_PRESS
  for _ in range(20):
    sim.step(v=25.0, tq=600.0, wheel=0.0, cmd=0.0, pressed=True)
  assert sim.cc.hand_flags & ccmod.HF_PRESS
  assert not sim.cc.hand_flags & ccmod.HF_HOD                           # the HOD bit is card.py's, never the controller's


def test_hand_flags_are_output_only_and_hod_stays_out_of_the_controller():
  src = open(os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/carcontroller.py")).read()
  assert src.count("self.hand_flags") == 2                              # init + the one assignment: nothing reads it
  assert src.count("hod_state") == 1   # Phase 148: only the hold-freeze onset (an auxiliary input to a lowering cap)
  card = open(os.path.join(ROOT, "openpilot/selfdrive/car/card.py")).read()
  assert "CS_SP.handFlags" in card and "'hod_state'" in card
  ctl = open(os.path.join(ROOT, "openpilot/selfdrive/controls/controlsd.py")).read()
  # HAND_HOD appears only in the learning-freeze condition
  uses = [ln for ln in ctl.splitlines() if "HAND_HOD" in ln.split("#")[0] and not ln.startswith("HAND_HOD")]
  assert len(uses) == 1 and "hand_now" in uses[0] and "LEARN_FREEZE_HOD" in uses[0]


def test_schema_field():
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message()
  m.handFlags = 7
  assert m.handFlags == 7 and math.isfinite(float(m.handFlags))
