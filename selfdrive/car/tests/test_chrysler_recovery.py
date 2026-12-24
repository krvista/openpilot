from random import Random
from types import SimpleNamespace

import pytest

from cereal import car
from opendbc.car import structs
from opendbc.car.chrysler.carcontroller import WK2TorqueRecovery
from opendbc.car.chrysler.values import CAR, CarControllerParams
from opendbc.car.lateral import apply_meas_steer_torque_limits
from openpilot.selfdrive.car.tests.test_chrysler_wind_down import make


LIMITS = CarControllerParams(SimpleNamespace(carFingerprint=CAR.JEEP_GRAND_CHEROKEE_2019))


def scene(sign=1):
  cs = structs.CarState(vEgo=25., canValid=True, steeringPressed=True, steeringTorque=-200 * sign, steeringTorqueEps=150 * sign)
  cc = car.CarControl.new_message(latActive=True, enabled=True, currentCurvature=-0.5 * sign / 625)
  cc.actuators.curvature = -1.6 * sign / 625
  return cc, cs


def enter_exit(sign=1, length=10):
  controller = WK2TorqueRecovery()
  cc, cs = scene(sign)
  last = sign * 170
  for _ in range(length):
    last = controller.update(cc, cs, sign * 200, last, LIMITS)
  cc.actuators.curvature = -0.6 * sign / 625
  for _ in range(10):
    last = controller.update(cc, cs, sign * 120, last, LIMITS)
  assert last == sign * 120
  return controller, cc, cs, last


@pytest.mark.parametrize("sign", [-1, 1])
def test_rebound_resumes_and_does_not_delay_wind_down(sign):
  recovery, cc, cs, last = enter_exit(sign)
  for value in [120, 123, 126, 129, 132, 135, 138, 140]:
    last = recovery.update(cc, cs, sign * 140, last, LIMITS)
    assert last == value * sign
  assert recovery.update(cc, cs, 0, last, LIMITS) == 132 * sign


@pytest.mark.parametrize("key,value", [
  ("leftBlindspot", True), ("rightBlindspot", True), ("leftBlinker", True), ("rightBlinker", True),
  ("steerFaultTemporary", True), ("steerFaultPermanent", True), ("canValid", False), ("steeringPressed", False),
  ("steeringTorque", -139), ("steeringTorque", 180), ("vEgo", 17.5),
])
def test_interruption_cancels_filter(key, value):
  recovery, cc, cs, last = enter_exit()
  setattr(cs, key, value)
  assert recovery.update(cc, cs, 140, last, LIMITS) == 123
  assert recovery.exit_frames == recovery.recovery_frames == 0


def test_maneuver_reentry_and_stale_or_invalid_targets():
  for kind in ("leftBlinker", "rightBlinker", "new_turn", "undertracking", "invalid", "expired", "short"):
    recovery, cc, cs, last = enter_exit(length=9 if kind == "short" else 10)
    if kind in ("leftBlinker", "rightBlinker"):
      setattr(cc, kind, True)
    elif kind == "new_turn":
      cc.actuators.curvature = -0.8 / 625
    elif kind == "undertracking":
      cc.currentCurvature = -0.1 / 625
    elif kind == "invalid":
      cc.actuators.curvature = float('nan')
    elif kind == "expired":
      for _ in range(60):
        last = recovery.update(cc, cs, 120, last, LIMITS)
    assert recovery.update(cc, cs, 140, last, LIMITS) == 123, kind


def test_preserves_high_demand_and_no_extra_authority_on_reversal():
  for sign in (-1, 1):
    cc, cs = scene(sign)
    controller = WK2TorqueRecovery()
    last = sign * 160
    for motor in [60, 100, 140, 80] * 20:
      cs.steeringTorqueEps = sign * motor
      expect = apply_meas_steer_torque_limits(235 * sign, last, cs.steeringTorqueEps, LIMITS)
      last = controller.update(cc, cs, 235 * sign, last, LIMITS)
      assert last == expect

    controller, cc, cs, last = enter_exit(sign)
    reference = last
    for request in [140] + [-200] * 60:
      reference = apply_meas_steer_torque_limits(request * sign, reference, cs.steeringTorqueEps, LIMITS)
      last = controller.update(cc, cs, request * sign, last, LIMITS)
      assert last * reference >= 0 and abs(last) <= abs(reference)
    assert last == reference


def test_repeated_dips_never_accumulate_or_bypass_limits():
  rng = Random(81)
  changed = 0
  for sign in (-1, 1):
    for _ in range(60):
      controller, cc, cs, last = enter_exit(sign)
      reference = last
      for step in range(80):
        request = sign * (rng.randint(85, 174) if step < 45 else rng.randint(-261, 261))
        cs.steeringTorqueEps = sign * rng.randint(-35, 210)
        reference = apply_meas_steer_torque_limits(request, reference, cs.steeringTorqueEps, LIMITS)
        output = controller.update(cc, cs, request, last, LIMITS)
        assert output == apply_meas_steer_torque_limits(output, last, cs.steeringTorqueEps, LIMITS)
        assert output * reference >= 0 and abs(output) <= abs(reference)
        assert abs(output - reference) <= LIMITS.STEER_DELTA_UP
        changed += output != reference
        last = output
  assert changed > 0


def test_real_controller_resets_on_disengagement():
  controller, state = make()
  cc, state.out = scene()
  cc_sp = structs.CarControlSP()
  controller.frame = 300
  controller.lkas_control_bit_prev = True
  controller.apply_torque_last = 170

  def transmit(request):
    cc.actuators.torque = request / LIMITS.STEER_MAX
    for _ in range(2):
      actuators, _ = controller.update(cc.as_reader(), cc_sp, state, 0)
    return actuators.torqueOutputCan

  for _ in range(10):
    transmit(200)
  cc.actuators.curvature = -0.6 / 625
  for _ in range(10):
    transmit(120)
  assert transmit(140) == 120
  cc.enabled = cc.latActive = False
  assert transmit(140) == 0
  assert controller.torque_recovery.exit_frames == 0
  assert controller.torque_recovery.reference is None
