"""Phase 167: entry points no phase test called. Controls.publish (controlsd) on a stubbed PubMaster: the real capnp
messages, so a field the schema does not have fails here and not on the first engaged frame in the car.

What it pins: the two sends and their order, every controlsState field the fork writes (laneDropout, steerCmdGapDeg,
steerFlags, laneOneSide*), the stock ones next to them, and the CarControl fields publish fills in (currentCurvature,
cruiseControl, hudControl, driverMonitoringEscalation), plus steer_limited_by_safety on the angle path."""
import types

import pytest

from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)

from opendbc.car.structs import car
from openpilot.cereal import log
import openpilot.selfdrive.controls.controlsd as cd

State = log.SelfdriveState.OpenpilotState


class _PM:
  def __init__(self):
    self.sent = []

  def send(self, service, dat):
    self.sent.append((service, dat))


class _SM(dict):
  def __init__(self, *a, **k):
    super().__init__(*a, **k)
    self.valid = {'driverAssistance': True}
    self.logMonoTime = {'longitudinalPlan': 111, 'modelV2': 222}


def mk(angle_cmd=3.5, wheel=1.0, out_angle=3.5, **over):
  s = cd.Controls.__new__(cd.Controls)
  cs = car.CarState.new_message(vEgo=20.0, steeringAngleDeg=wheel, vCruiseCluster=90.0, canValid=True)
  cs.cruiseState.enabled = True
  co = types.SimpleNamespace(actuatorsOutput=types.SimpleNamespace(steeringAngleDeg=out_angle, torque=0.0))
  s.sm = _SM({
    'carState': cs,
    'carOutput': co,
    'longitudinalPlan': types.SimpleNamespace(shouldStop=False, hasLead=True),
    'selfdriveState': types.SimpleNamespace(personality=types.SimpleNamespace(raw=1), alertHudVisual=car.CarControl.HUDControl.VisualAlert.none,
                                            state=State.enabled),
    'driverAssistance': types.SimpleNamespace(leftLaneDeparture=True, rightLaneDeparture=False),
    'driverMonitoringState': types.SimpleNamespace(noResponseForceDecel=False),
  })
  s.pm = _PM()
  s.CP = types.SimpleNamespace(steerControlType=car.CarParams.SteerControlType.angle, openpilotLongitudinalControl=False,
                               pcmCruise=True, lateralTuning=types.SimpleNamespace(which=lambda: 'pid'))
  s.CP_SP = types.SimpleNamespace(pcmCruiseSpeed=True)
  s.curvature, s.desired_curvature = 1.5e-3, 2.5e-3
  s.calibrated_pose = None
  s.lane_dropout = True
  s.steer_flags = 0b1010
  s.lane_oneside = cd.LaneOneSideGate(cd.DT_CTRL)
  s.lane_oneside.latched, s.lane_oneside.err_l, s.lane_oneside.err_r = True, 0.25, -0.5
  s.LoC = types.SimpleNamespace(long_control_state=car.CarControl.Actuators.LongControlState.off, pid=types.SimpleNamespace(p=0.1, i=0.2, f=0.3))
  s.steer_limited_by_safety = False
  s._lat_active_raw = True
  for k, v in over.items():
    setattr(s, k, v)
  CC = car.CarControl.new_message()
  CC.enabled = CC.latActive = True
  CC.actuators.steeringAngleDeg = angle_cmd
  lac = log.ControlsState.LateralAngleState.new_message()
  lac.active = True
  lac.steeringAngleDesiredDeg = angle_cmd
  return s, CC, lac


def publish(**kw):
  s, CC, lac = mk(**kw)
  cd.Controls.publish(s, CC, lac)
  return s, CC, [x[0] for x in s.pm.sent], s.pm.sent[0][1], s.pm.sent[1][1]


def test_publish_sends_controls_state_then_car_control():
  s, CC, names, dat, cc_send = publish()
  assert names == ['controlsState', 'carControl']
  assert dat.which() == 'controlsState' and cc_send.which() == 'carControl'
  assert dat.valid is True and cc_send.valid is True
  s.sm['carState'].canValid = False                              # both messages carry carState.canValid
  cd.Controls.publish(s, CC, log.ControlsState.LateralAngleState.new_message())
  assert s.pm.sent[2][1].valid is False and s.pm.sent[3][1].valid is False


def test_publish_controls_state_fields():
  s, CC, _, dat, _ = publish(angle_cmd=3.5, wheel=1.0)
  cs = dat.controlsState
  assert cs.curvature == pytest.approx(1.5e-3) and cs.desiredCurvature == pytest.approx(2.5e-3)
  assert cs.longitudinalPlanMonoTime == 111 and cs.lateralPlanMonoTime == 222
  # the fork's fields
  assert cs.laneDropout is True                                  # Phase 39
  assert cs.steerCmdGapDeg == pytest.approx(2.5)                 # request - wheel (angle platforms)
  assert cs.steerFlags == 0b1010                                 # Phase 46
  assert cs.laneOneSide is False and cs.laneOneSideErrLeftM == 0.0 and cs.laneOneSideErrRightM == 0.0   # LANE_ONESIDE_LOG off
  assert cs.upAccelCmd == pytest.approx(0.1) and cs.uiAccelCmd == pytest.approx(0.2) and cs.ufAccelCmd == pytest.approx(0.3)
  assert cs.forceDecel is False
  assert cs.lateralControlState.which() == 'angleState' and cs.lateralControlState.angleState.active is True
  assert cs.lateralControlState.angleState.steeringAngleDesiredDeg == pytest.approx(3.5)


def test_publish_lane_oneside_fields_follow_their_log_switch(monkeypatch):
  assert cd.LANE_ONESIDE_LOG is False
  monkeypatch.setattr(cd, "LANE_ONESIDE_LOG", True)
  cs = publish()[3].controlsState
  assert cs.laneOneSide is True and cs.laneOneSideErrLeftM == pytest.approx(0.25) and cs.laneOneSideErrRightM == pytest.approx(-0.5)
  # an instance without the gate (built without __init__): the defaults, no exception
  cs = publish(lane_oneside=None)[3].controlsState
  assert cs.laneOneSide is False and cs.laneOneSideErrLeftM == 0.0


def test_publish_fills_car_control():
  s, CC, _, dat, cc_send = publish()
  out = cc_send.carControl
  assert out.currentCurvature == pytest.approx(1.5e-3)
  assert out.latActive is True and out.actuators.steeringAngleDeg == pytest.approx(3.5)   # what state_control decided, untouched
  # pcmCruise car, enabled, no op longitudinal: no override, no cancel, no resume (not at standstill)
  assert (out.cruiseControl.override, out.cruiseControl.cancel, out.cruiseControl.resume) == (False, False, False)
  hud = out.hudControl
  assert hud.setSpeed == pytest.approx(25.0) and hud.speedVisible and hud.lanesVisible and hud.leadVisible
  assert hud.leadDistanceBars == 2 and hud.leftLaneVisible and hud.rightLaneVisible
  assert hud.leftLaneDepart is True and hud.rightLaneDepart is False
  assert out.driverMonitoringEscalation is False


def test_publish_force_decel_and_cancel():
  s, CC, lac = mk()
  s.sm['driverMonitoringState'].noResponseForceDecel = True
  CC.enabled = False                                             # cruise still engaged in the car: cancel it
  cd.Controls.publish(s, CC, lac)
  assert s.pm.sent[0][1].controlsState.forceDecel is True
  out = s.pm.sent[1][1].carControl
  assert out.driverMonitoringEscalation is True and out.cruiseControl.cancel is True and not out.hudControl.speedVisible
  s, CC, lac = mk()
  s.sm['selfdriveState'].state = State.softDisabling
  cd.Controls.publish(s, CC, lac)
  assert s.pm.sent[0][1].controlsState.forceDecel is True


def test_publish_steer_limited_by_safety_on_the_angle_path():
  thr = cd.STEER_ANGLE_SATURATION_THRESHOLD
  assert publish(angle_cmd=3.5, out_angle=3.5 - thr + 0.1)[0].steer_limited_by_safety is False
  assert publish(angle_cmd=3.5, out_angle=3.5 - thr - 0.1)[0].steer_limited_by_safety is True
  # lateral not active this frame (Phase 138: one get_lat_active per frame): the flag keeps its value
  assert publish(angle_cmd=3.5, out_angle=-20.0, _lat_active_raw=False)[0].steer_limited_by_safety is False
  assert publish(angle_cmd=3.5, out_angle=3.5, _lat_active_raw=False, steer_limited_by_safety=True)[0].steer_limited_by_safety is True
